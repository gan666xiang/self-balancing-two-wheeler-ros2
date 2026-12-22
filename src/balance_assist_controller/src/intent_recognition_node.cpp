#include "balance_assist_controller/intent_recognition_node.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <numeric>
#include <stdexcept>
#include <sys/stat.h>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>

namespace balance_assist_controller
{
namespace
{
constexpr double kRadToDeg = 180.0 / M_PI;
constexpr double kDegToRad = M_PI / 180.0;

double safe_ratio(double value, double ref)
{
  if (std::abs(ref) < 1e-9)
  {
    return 0.0;
  }
  return value / ref;
}

double clamp_value(double value, double min_value, double max_value)
{
  return std::max(min_value, std::min(max_value, value));
}

double clamp01(double value)
{
  return clamp_value(value, 0.0, 1.0);
}

double low_pass_alpha(double dt, double tau)
{
  if (dt <= 0.0)
  {
    return 1.0;
  }
  if (tau <= 1e-6)
  {
    return 1.0;
  }
  return clamp01(dt / (tau + dt));
}

double mean_or_zero(const std::deque<double>& values)
{
  if (values.empty())
  {
    return 0.0;
  }
  return std::accumulate(values.begin(), values.end(), 0.0) /
         static_cast<double>(values.size());
}

double median_or_zero(std::vector<double> values)
{
  if (values.empty())
  {
    return 0.0;
  }

  std::sort(values.begin(), values.end());
  const std::size_t mid = values.size() / 2;
  if (values.size() % 2 == 0)
  {
    return 0.5 * (values[mid - 1] + values[mid]);
  }
  return values[mid];
}

void push_bounded(std::deque<double>& values, double value, std::size_t max_size)
{
  values.push_back(value);
  while (values.size() > max_size)
  {
    values.pop_front();
  }
}

void push_bounded(std::deque<std::pair<double, double>>& values,
                  const std::pair<double, double>& value, std::size_t max_size)
{
  values.push_back(value);
  while (values.size() > max_size)
  {
    values.pop_front();
  }
}

double integrate_window_samples(const std::deque<std::pair<double, double>>& samples,
                                double max_dt)
{
  if (samples.size() < 2)
  {
    return 0.0;
  }

  double integral = 0.0;
  max_dt = std::max(1e-3, max_dt);
  for (std::size_t i = 1; i < samples.size(); ++i)
  {
    double dt = samples[i].first - samples[i - 1].first;
    if (dt <= 0.0)
    {
      continue;
    }
    dt = std::min(dt, max_dt);
    integral += 0.5 * (samples[i - 1].second + samples[i].second) * dt;
  }
  return integral;
}
}  // namespace

IntentRecognitionNode::IntentRecognitionNode()
: Node("intent_recognition")
{
  const auto package_share_directory =
      ament_index_cpp::get_package_share_directory("balance_assist_controller");
  param_file_path_ = package_share_directory + "/config/controller_params.yaml";
  declare_parameter<std::string>("param_file_path", param_file_path_);
  param_file_path_ = get_parameter("param_file_path").as_string();
  config_.param_file_path = param_file_path_;
  reload_parameters_from_file();

  struct stat file_stat;
  if (stat(param_file_path_.c_str(), &file_stat) == 0)
  {
    last_param_file_modified_time_ = file_stat.st_mtime;
  }

  intent_input_subscriber_ = create_subscription<can_msgs::msg::IntentInput>(
      "intent_input", 10,
      std::bind(&IntentRecognitionNode::intent_input_callback, this,
                std::placeholders::_1));
  parameter_reload_subscriber_ = create_subscription<std_msgs::msg::Empty>(
      "controller_params_reloaded", rclcpp::QoS(1).reliable(),
      std::bind(&IntentRecognitionNode::parameter_reload_callback, this,
                std::placeholders::_1));

  intent_value_publisher_ = create_publisher<std_msgs::msg::Float64>(
      config_.INTENT_VALUE_TOPIC, 10);
  intent_unfiltered_value_publisher_ = create_publisher<std_msgs::msg::Float64>(
      config_.INTENT_UNFILTERED_VALUE_TOPIC, 10);
  intent_integral_publisher_ = create_publisher<std_msgs::msg::Float64>(
      config_.INTENT_INTEGRAL_TOPIC, 10);
  intent_target_heading_publisher_ = create_publisher<std_msgs::msg::Float64>(
      config_.INTENT_TARGET_HEADING_TOPIC, 10);

  reset_intent_integral_service_ = create_service<std_srvs::srv::Trigger>(
      "reset_intent_integral",
      std::bind(&IntentRecognitionNode::reset_intent_integral_callback, this,
                std::placeholders::_1, std::placeholders::_2));
  param_reload_timer_ = create_wall_timer(
      std::chrono::seconds(1),
      std::bind(&IntentRecognitionNode::periodic_param_check, this));

  RCLCPP_INFO(
      get_logger(),
      "意图识别节点已启动，输入: /intent_input，输出: %s, %s, %s, %s",
      config_.INTENT_VALUE_TOPIC.c_str(),
      config_.INTENT_UNFILTERED_VALUE_TOPIC.c_str(),
      config_.INTENT_INTEGRAL_TOPIC.c_str(),
      config_.INTENT_TARGET_HEADING_TOPIC.c_str());
}

void IntentRecognitionNode::intent_input_callback(
    const can_msgs::msg::IntentInput::SharedPtr msg)
{
  if (!std::isfinite(msg->dt) || msg->dt <= 0.0)
  {
    return;
  }

  RobotState state;
  state.u = msg->u;
  state.v = msg->v;
  state.r = msg->r;
  state.phi = msg->phi;
  state.theta = msg->theta;
  state.p = msg->p;
  state.x = msg->x;
  state.y = msg->y;
  state.delta = msg->delta;
  state.p_delta = msg->p_delta;
  state.F_xf = msg->f_xf;

  sim_time_ = msg->sim_time;
  update_intent_recognition(state, msg->dt, msg->lateral_accel_g);
}

void IntentRecognitionNode::parameter_reload_callback(
    const std_msgs::msg::Empty::SharedPtr msg)
{
  (void)msg;
  reload_parameters_from_file();
}

void IntentRecognitionNode::periodic_param_check()
{
  struct stat file_stat;
  if (stat(param_file_path_.c_str(), &file_stat) == 0 &&
      file_stat.st_mtime != last_param_file_modified_time_)
  {
    reload_parameters_from_file();
    last_param_file_modified_time_ = file_stat.st_mtime;
  }
}

void IntentRecognitionNode::reload_parameters_from_file()
{
  if (!std::filesystem::exists(param_file_path_))
  {
    RCLCPP_ERROR(
        get_logger(), "意图识别参数文件不存在: %s，继续使用当前参数",
        param_file_path_.c_str());
    return;
  }
  try {
    config_.load_from_file(param_file_path_);
  } catch (const std::exception& error) {
    RCLCPP_ERROR(get_logger(), "Rejected intent parameter reload; retained configuration: %s",
        error.what());
    return;
  }
  RCLCPP_INFO(get_logger(), "意图识别参数已从控制器参数文件加载");
}

void IntentRecognitionNode::reset_intent_integral_callback(
    const std_srvs::srv::Trigger::Request::SharedPtr request,
    std_srvs::srv::Trigger::Response::SharedPtr response)
{
  (void)request;
  auto& s = intent_recognition_state_;
  intent_integral_value_ = 0.0;
  s.previous_intent_value = s.intent_value;
  s.previous_intent_time_sec = sim_time_;
  s.previous_intent_valid = true;
  publish_intent_outputs();
  response->success = true;
  response->message = "Intent integral reset";
  RCLCPP_INFO(get_logger(), "意图积分已按手动指令清零");
}

double IntentRecognitionNode::normalize_angle(double angle) const
{
  while (angle > M_PI)
  {
    angle -= 2.0 * M_PI;
  }
  while (angle < -M_PI)
  {
    angle += 2.0 * M_PI;
  }
  return angle;
}

void IntentRecognitionNode::reset_intent_recognition_state(bool publish_zero)
{
  const bool previous_intent_valid =
      intent_recognition_state_.previous_intent_valid;
  const double previous_intent_value =
      intent_recognition_state_.previous_intent_value;
  const double previous_intent_time_sec =
      intent_recognition_state_.previous_intent_time_sec;

  intent_recognition_state_ = IntentRecognitionState();
  intent_recognition_state_.was_enabled = config_.INTENT_RECOGNITION_ENABLED;
  intent_recognition_state_.previous_intent_valid = previous_intent_valid;
  intent_recognition_state_.previous_intent_value = previous_intent_value;
  intent_recognition_state_.previous_intent_time_sec = previous_intent_time_sec;
  if (publish_zero)
  {
    publish_intent_outputs();
  }
}

double IntentRecognitionNode::compute_intent_window_integral() const
{
  return integrate_window_samples(intent_recognition_state_.roll_window_samples,
                                  config_.INTENT_MAX_DT);
}

void IntentRecognitionNode::update_intent_integral(double now_sec)
{
  auto& s = intent_recognition_state_;
  if (!std::isfinite(now_sec))
  {
    return;
  }

  if (std::abs(s.intent_value) < 1e-9)
  {
    s.previous_intent_value = 0.0;
    s.previous_intent_time_sec = now_sec;
    s.previous_intent_valid = true;
    return;
  }

  if (!s.previous_intent_valid)
  {
    s.previous_intent_value = s.intent_value;
    s.previous_intent_time_sec = now_sec;
    s.previous_intent_valid = true;
    return;
  }

  const double dt = now_sec - s.previous_intent_time_sec;
  if (dt <= 0.0 || dt > std::max(1e-3, config_.INTENT_MAX_DT))
  {
    s.previous_intent_value = s.intent_value;
    s.previous_intent_time_sec = now_sec;
    return;
  }

  intent_integral_value_ +=
      0.5 * (s.previous_intent_value + s.intent_value) * dt;
  s.previous_intent_value = s.intent_value;
  s.previous_intent_time_sec = now_sec;
}

void IntentRecognitionNode::update_intent_target_heading(double current_heading_rad,
                                                     double now_sec, double dt)
{
  auto& s = intent_recognition_state_;
  if (!config_.INTENT_TARGET_HEADING_ENABLED)
  {
    s.target_heading_valid = false;
    return;
  }
  if (!std::isfinite(current_heading_rad) || !std::isfinite(now_sec))
  {
    return;
  }

  current_heading_rad = normalize_angle(current_heading_rad);
  if (!s.target_heading_valid)
  {
    s.target_heading_rad = current_heading_rad;
    s.previous_target_heading_time_sec = now_sec;
    s.target_heading_valid = true;
    return;
  }

  double heading_dt = now_sec - s.previous_target_heading_time_sec;
  if (heading_dt < 0.0)
  {
    s.target_heading_rad = current_heading_rad;
    s.previous_target_heading_time_sec = now_sec;
    return;
  }
  if (heading_dt <= 0.0)
  {
    heading_dt = dt;
  }
  heading_dt = clamp_value(heading_dt, 0.0, std::max(1e-3, config_.INTENT_MAX_DT));
  if (heading_dt <= 0.0)
  {
    return;
  }

  double proportional_command = 0.0;
  if (std::abs(s.intent_value) >= std::abs(config_.INTENT_TARGET_HEADING_DEADBAND))
  {
    proportional_command = s.intent_value;
  }

  const double rate_limit = std::abs(config_.INTENT_TARGET_HEADING_MAX_RATE_DEG_S);
  const double target_rate_deg_s = clamp_value(
      proportional_command * config_.INTENT_TARGET_HEADING_GAIN_DEG_S,
      -rate_limit, rate_limit);

  s.target_heading_rad =
      normalize_angle(s.target_heading_rad + target_rate_deg_s * kDegToRad * heading_dt);
  s.previous_target_heading_time_sec = now_sec;
}

void IntentRecognitionNode::update_intent_disturbance_classification(
    double now_sec, double roll_deg, double yaw_rate_deg_s, double lateral_accel_g)
{
  auto& s = intent_recognition_state_;
  if (!s.classifier_first_sample_valid)
  {
    s.classifier_first_sample_valid = true;
    s.classifier_first_sample_time_sec = now_sec;
  }

  IntentClassifierSample sample;
  sample.time_sec = now_sec;
  sample.roll_deg = roll_deg;
  sample.roll_rate_deg_s = s.derivative_deg_s;
  sample.yaw_rate_deg_s = yaw_rate_deg_s;
  sample.lateral_accel_g = lateral_accel_g;
  s.classifier_samples.push_back(sample);

  const double keep_sec =
      std::max({ config_.INTENT_HISTORY_SEC + config_.INTENT_GUARD_SEC +
                     config_.INTENT_WINDOW_SEC + 0.5,
                 config_.INTENT_MAX_DT + config_.INTENT_WINDOW_SEC + 0.5,
                 0.5 });
  const double min_time = now_sec - keep_sec;
  while (!s.classifier_samples.empty() &&
         s.classifier_samples.front().time_sec < min_time)
  {
    s.classifier_samples.pop_front();
  }

  s.human_disturbance_score = 0.0;
  s.is_human_disturbance = false;
  if (s.classifier_samples.size() < 3)
  {
    return;
  }

  const double history_ready_sec = now_sec - s.classifier_first_sample_time_sec;
  if (history_ready_sec < config_.INTENT_MIN_HISTORY_READY_SEC)
  {
    return;
  }

  const double baseline_start = now_sec - config_.INTENT_HISTORY_SEC;
  const double baseline_end = now_sec - config_.INTENT_GUARD_SEC;
  std::vector<double> baseline_roll_samples;
  std::vector<double> baseline_sample_times;
  std::vector<double> pre_lateral_accel_abs_values;
  for (const auto& item : s.classifier_samples)
  {
    if (baseline_start <= item.time_sec && item.time_sec <= baseline_end)
    {
      baseline_roll_samples.push_back(item.roll_deg);
      baseline_sample_times.push_back(item.time_sec);
      pre_lateral_accel_abs_values.push_back(std::abs(item.lateral_accel_g));
    }
  }
  if (baseline_roll_samples.empty() || baseline_sample_times.empty())
  {
    return;
  }

  const double baseline_span_sec =
      baseline_sample_times.back() - baseline_sample_times.front();
  const double baseline_required_span_sec =
      config_.INTENT_HISTORY_SEC *
      clamp01(config_.INTENT_MIN_BASELINE_COVERAGE);
  if (baseline_span_sec < baseline_required_span_sec)
  {
    return;
  }

  const double baseline_roll_deg = median_or_zero(baseline_roll_samples);
  const double current_roll_dev_deg = roll_deg - baseline_roll_deg;
  const double current_abs_dev_deg = std::abs(current_roll_dev_deg);
  if (current_abs_dev_deg < config_.INTENT_ONSET_THRESHOLD_DEG)
  {
    return;
  }

  const double current_sign = current_roll_dev_deg >= 0.0 ? 1.0 : -1.0;
  std::vector<IntentClassifierSample> recent_samples;
  for (const auto& item : s.classifier_samples)
  {
    if (item.time_sec >= now_sec - config_.INTENT_WINDOW_SEC)
    {
      recent_samples.push_back(item);
    }
  }
  if (recent_samples.size() < 3)
  {
    return;
  }

  std::size_t onset_index = recent_samples.size();
  for (std::size_t i = 0; i < recent_samples.size(); ++i)
  {
    const double sample_dev_deg = recent_samples[i].roll_deg - baseline_roll_deg;
    if (std::abs(sample_dev_deg) >= config_.INTENT_ONSET_THRESHOLD_DEG &&
        sample_dev_deg * current_sign > 0.0)
    {
      onset_index = i;
      break;
    }
  }
  if (onset_index >= recent_samples.size())
  {
    return;
  }

  std::vector<IntentClassifierSample> event_samples(recent_samples.begin() +
                                                        onset_index,
                                                    recent_samples.end());
  if (event_samples.size() < 3)
  {
    return;
  }

  std::vector<double> event_devs_deg;
  std::vector<double> event_abs_rates_deg_s;
  std::vector<double> event_abs_yaw_rates_deg_s;
  std::vector<double> event_abs_lateral_accel_g;
  double same_side_area_deg_s = 0.0;
  int same_side_samples = 0;
  int opposite_side_samples = 0;
  int sign_flip_count = 0;
  int previous_sign = 0;
  for (const auto& item : event_samples)
  {
    const double dev_deg = item.roll_deg - baseline_roll_deg;
    event_devs_deg.push_back(dev_deg);
    event_abs_rates_deg_s.push_back(std::abs(item.roll_rate_deg_s));
    event_abs_yaw_rates_deg_s.push_back(std::abs(item.yaw_rate_deg_s));
    event_abs_lateral_accel_g.push_back(std::abs(item.lateral_accel_g));

    if (std::abs(dev_deg) >= config_.INTENT_SIGN_DEADBAND_DEG)
    {
      const int sign = dev_deg >= 0.0 ? 1 : -1;
      if (sign * static_cast<int>(current_sign) > 0)
      {
        ++same_side_samples;
      }
      else
      {
        ++opposite_side_samples;
      }

      if (previous_sign != 0 && sign != previous_sign)
      {
        ++sign_flip_count;
      }
      previous_sign = sign;
    }
  }

  double peak_abs_dev_deg = 0.0;
  for (double dev : event_devs_deg)
  {
    peak_abs_dev_deg = std::max(peak_abs_dev_deg, std::abs(dev));
  }
  const double peak_abs_rate_deg_s =
      event_abs_rates_deg_s.empty()
          ? 0.0
          : *std::max_element(event_abs_rates_deg_s.begin(),
                              event_abs_rates_deg_s.end());
  const double event_duration_sec =
      std::max(0.0, now_sec - event_samples.front().time_sec);

  for (std::size_t i = 1; i < event_samples.size(); ++i)
  {
    const double dt = std::max(0.0,
                               event_samples[i].time_sec -
                                   event_samples[i - 1].time_sec);
    const double prev_dev = event_devs_deg[i - 1];
    const double curr_dev = event_devs_deg[i];
    const double prev_same_side =
        prev_dev * current_sign > config_.INTENT_SIGN_DEADBAND_DEG
            ? std::abs(prev_dev)
            : 0.0;
    const double curr_same_side =
        curr_dev * current_sign > config_.INTENT_SIGN_DEADBAND_DEG
            ? std::abs(curr_dev)
            : 0.0;
    same_side_area_deg_s += 0.5 * (prev_same_side + curr_same_side) * dt;
  }

  double path_deg = 0.0;
  for (std::size_t i = 1; i < event_devs_deg.size(); ++i)
  {
    path_deg += std::abs(event_devs_deg[i] - event_devs_deg[i - 1]);
  }
  const double net_dev_deg = event_devs_deg.back() - event_devs_deg.front();
  const double monotonicity = clamp01(std::abs(net_dev_deg) / std::max(path_deg, 1e-6));

  int aligned_steps = 0;
  int considered_steps = 0;
  for (std::size_t i = 1; i < event_devs_deg.size(); ++i)
  {
    const double step_deg = event_devs_deg[i] - event_devs_deg[i - 1];
    if (std::abs(step_deg) < 0.05)
    {
      continue;
    }
    ++considered_steps;
    if (step_deg * current_sign >= 0.0)
    {
      ++aligned_steps;
    }
  }
  const double sign_consistency =
      considered_steps > 0
          ? static_cast<double>(aligned_steps) / static_cast<double>(considered_steps)
          : monotonicity;

  const double roll_component = clamp01(safe_ratio(
      peak_abs_dev_deg - config_.INTENT_ONSET_THRESHOLD_DEG,
      config_.INTENT_PEAK_THRESHOLD_DEG - config_.INTENT_ONSET_THRESHOLD_DEG));
  const double current_roll_component = clamp01(safe_ratio(
      current_abs_dev_deg - config_.INTENT_ONSET_THRESHOLD_DEG,
      config_.INTENT_PEAK_THRESHOLD_DEG - config_.INTENT_ONSET_THRESHOLD_DEG));
  const double rate_mean =
      std::accumulate(event_abs_rates_deg_s.begin(), event_abs_rates_deg_s.end(), 0.0) /
      static_cast<double>(event_abs_rates_deg_s.size());
  const double rate_component =
      clamp01(safe_ratio(rate_mean, config_.INTENT_RATE_THRESHOLD_DEG_S));
  const double duration_component =
      clamp01(safe_ratio(event_duration_sec, config_.INTENT_HOLD_TIME_REF_SEC));
  const int signed_sample_count = same_side_samples + opposite_side_samples;
  const double same_side_ratio =
      signed_sample_count > 0
          ? static_cast<double>(same_side_samples) /
                static_cast<double>(signed_sample_count)
          : 0.0;
  const double sustained_integral_component = clamp01(
      safe_ratio(same_side_area_deg_s,
                 config_.INTENT_SUSTAINED_INTEGRAL_REF_DEG_S));
  const double flip_ratio =
      event_samples.size() > 1
          ? static_cast<double>(sign_flip_count) /
                static_cast<double>(event_samples.size() - 1)
          : 0.0;
  const double shake_penalty = clamp01(
      0.50 * (1.0 - sign_consistency) +
      0.30 * (1.0 - monotonicity) +
      0.20 * flip_ratio);
  const double yaw_rate_mean =
      std::accumulate(event_abs_yaw_rates_deg_s.begin(),
                      event_abs_yaw_rates_deg_s.end(), 0.0) /
      static_cast<double>(event_abs_yaw_rates_deg_s.size());
  const double yaw_component = clamp01(safe_ratio(yaw_rate_mean, 20.0));
  const double pre_lateral_accel_abs_mean =
      pre_lateral_accel_abs_values.empty()
          ? 0.0
          : std::accumulate(pre_lateral_accel_abs_values.begin(),
                            pre_lateral_accel_abs_values.end(), 0.0) /
                static_cast<double>(pre_lateral_accel_abs_values.size());
  const double peak_lateral_accel_abs =
      event_abs_lateral_accel_g.empty()
          ? 0.0
          : *std::max_element(event_abs_lateral_accel_g.begin(),
                              event_abs_lateral_accel_g.end());
  const double shock_ratio =
      peak_lateral_accel_abs / std::max(pre_lateral_accel_abs_mean + 0.02, 0.02);
  const double shock_penalty = clamp01((shock_ratio - 2.5) / 4.0);

  s.human_disturbance_score =
      config_.INTENT_DURATION_WEIGHT * duration_component +
      config_.INTENT_SAME_SIDE_WEIGHT * same_side_ratio +
      config_.INTENT_INTEGRAL_WEIGHT * sustained_integral_component +
      config_.INTENT_STABILITY_WEIGHT *
          (0.5 * monotonicity + 0.5 * sign_consistency) +
      config_.INTENT_RATE_WEIGHT * rate_component +
      -config_.INTENT_ROLL_WEIGHT *
          (0.5 * roll_component + 0.5 * current_roll_component) +
      0.04 * yaw_component -
      config_.INTENT_SHAKE_PENALTY_WEIGHT * shake_penalty -
      config_.INTENT_SHOCK_PENALTY_WEIGHT * shock_penalty;
  s.human_disturbance_score = clamp01(s.human_disturbance_score);

  const bool large_roll_trigger =
      peak_abs_dev_deg >= config_.INTENT_LARGE_ROLL_THRESHOLD_DEG &&
      peak_abs_rate_deg_s >= config_.INTENT_LARGE_ROLL_RATE_THRESHOLD_DEG_S &&
      sign_consistency >= config_.INTENT_LARGE_ROLL_SIGN_CONSISTENCY &&
      event_duration_sec >= config_.INTENT_MIN_DURATION_SEC &&
      same_side_ratio >= 0.70 &&
      shake_penalty < 0.35;
  if (large_roll_trigger)
  {
    s.human_disturbance_score =
        std::max(s.human_disturbance_score,
                 clamp01(config_.INTENT_LARGE_ROLL_SCORE_FLOOR));
  }
  s.is_human_disturbance =
      s.human_disturbance_score >= config_.INTENT_CLASSIFIER_THRESHOLD;
}

void IntentRecognitionNode::publish_intent_outputs()
{
  const auto& s = intent_recognition_state_;

  if (intent_value_publisher_)
  {
    std_msgs::msg::Float64 msg;
    msg.data = s.intent_value;
    intent_value_publisher_->publish(msg);
  }

  if (intent_unfiltered_value_publisher_)
  {
    std_msgs::msg::Float64 msg;
    msg.data = s.unfiltered_intent_value;
    intent_unfiltered_value_publisher_->publish(msg);
  }

  if (intent_integral_publisher_)
  {
    std_msgs::msg::Float64 msg;
    msg.data = intent_integral_value_;
    intent_integral_publisher_->publish(msg);
  }

  if (intent_target_heading_publisher_ && s.target_heading_valid)
  {
    std_msgs::msg::Float64 msg;
    msg.data = normalize_angle(s.target_heading_rad);
    intent_target_heading_publisher_->publish(msg);
  }
}

void IntentRecognitionNode::update_intent_recognition(
    const RobotState& state, double dt, double lateral_accel_g)
{
  if (!config_.INTENT_RECOGNITION_ENABLED)
  {
    if (intent_recognition_state_.was_enabled)
    {
      reset_intent_recognition_state(true);
      intent_recognition_state_.was_enabled = false;
      RCLCPP_INFO(this->get_logger(), "意图识别已关闭");
    }
    return;
  }

  if (!intent_recognition_state_.was_enabled)
  {
    reset_intent_recognition_state(false);
    RCLCPP_INFO(this->get_logger(), "意图识别已开启");
  }

  if (!std::isfinite(dt) || dt <= 0.0)
  {
    return;
  }
  dt = std::min(dt, std::max(1e-3, config_.INTENT_MAX_DT));

  auto& s = intent_recognition_state_;
  const double now_sec = sim_time_;
  const double raw_roll_deg = state.theta * kRadToDeg;
  const double current_heading_rad = normalize_angle(state.phi);
  const double speed_m_s = std::abs(state.u);
  const double yaw_rate_deg_s = std::abs(state.r * kRadToDeg);
  const double raw_roll_rate_deg_s = state.p * kRadToDeg;
  // eps_actual_angle is reported in degrees in the real-car CAN message, so
  // p_delta derived from it is already deg/s.
  const double raw_delta_dot_deg_s = state.p_delta;

  if (!std::isfinite(raw_roll_deg) || !std::isfinite(current_heading_rad))
  {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *get_clock(), 5000,
                         "意图识别收到非有限姿态，跳过该样本");
    return;
  }

  if (config_.INTENT_FILTER_ENABLED)
  {
    if (!s.filter_initialized)
    {
      s.filtered_roll_deg = raw_roll_deg;
      s.filtered_roll_rate_deg_s =
          std::isfinite(raw_roll_rate_deg_s) ? raw_roll_rate_deg_s : 0.0;
      s.filtered_delta_dot_deg_s =
          std::isfinite(raw_delta_dot_deg_s) ? raw_delta_dot_deg_s : 0.0;
      s.filter_initialized = true;
    }
    else
    {
      const double roll_alpha =
          low_pass_alpha(dt, config_.INTENT_ROLL_FILTER_TAU_SEC);
      s.filtered_roll_deg += roll_alpha * (raw_roll_deg - s.filtered_roll_deg);

      if (std::isfinite(raw_roll_rate_deg_s))
      {
        const double rate_alpha =
            low_pass_alpha(dt, config_.INTENT_RATE_FILTER_TAU_SEC);
        s.filtered_roll_rate_deg_s +=
            rate_alpha * (raw_roll_rate_deg_s - s.filtered_roll_rate_deg_s);
      }

      if (std::isfinite(raw_delta_dot_deg_s))
      {
        const double delta_dot_alpha =
            low_pass_alpha(dt, config_.INTENT_DELTA_DOT_FILTER_TAU_SEC);
        s.filtered_delta_dot_deg_s +=
            delta_dot_alpha *
            (raw_delta_dot_deg_s - s.filtered_delta_dot_deg_s);
      }
    }
  }

  const double roll_deg =
      config_.INTENT_FILTER_ENABLED ? s.filtered_roll_deg : raw_roll_deg;
  const double roll_rate_deg_s =
      config_.INTENT_FILTER_ENABLED ? s.filtered_roll_rate_deg_s
                                    : raw_roll_rate_deg_s;
  s.delta_dot_deg_s =
      config_.INTENT_FILTER_ENABLED ? s.filtered_delta_dot_deg_s
                                    : raw_delta_dot_deg_s;

  if (s.previous_roll_valid)
  {
    s.delta_theta_deg = roll_deg - s.previous_roll_deg;
    if (std::isfinite(roll_rate_deg_s))
    {
      s.derivative_deg_s = roll_rate_deg_s;
    }
    else
    {
      s.derivative_deg_s = s.delta_theta_deg / dt;
    }
  }
  else
  {
    s.delta_theta_deg = 0.0;
    s.derivative_deg_s = 0.0;
    s.previous_roll_valid = true;
  }
  s.previous_roll_deg = roll_deg;

  const std::size_t history_size =
      static_cast<std::size_t>(std::max(1, config_.INTENT_WINDOW_SIZE));
  push_bounded(s.roll_window_samples, { now_sec, roll_deg }, history_size);
  s.integral_deg_s = compute_intent_window_integral();
  push_bounded(s.speed_history, speed_m_s, history_size);
  push_bounded(s.theta_history, roll_deg, history_size);
  push_bounded(s.p_history, s.derivative_deg_s, history_size);
  push_bounded(s.delta_dot_history, s.delta_dot_deg_s, history_size);

  if (s.previous_unfiltered_roll_valid)
  {
    s.unfiltered_delta_theta_deg =
        raw_roll_deg - s.previous_unfiltered_roll_deg;
  }
  else
  {
    s.unfiltered_delta_theta_deg = 0.0;
    s.previous_unfiltered_roll_valid = true;
  }
  s.previous_unfiltered_roll_deg = raw_roll_deg;
  push_bounded(s.unfiltered_roll_window_samples,
               { now_sec, raw_roll_deg }, history_size);
  s.unfiltered_integral_deg_s =
      integrate_window_samples(s.unfiltered_roll_window_samples,
                               config_.INTENT_MAX_DT);
  push_bounded(s.unfiltered_speed_history, speed_m_s, history_size);
  push_bounded(s.unfiltered_theta_history, raw_roll_deg, history_size);
  push_bounded(s.unfiltered_p_history, raw_roll_rate_deg_s, history_size);
  push_bounded(s.unfiltered_delta_dot_history, raw_delta_dot_deg_s, history_size);

  update_intent_disturbance_classification(now_sec, roll_deg, yaw_rate_deg_s,
                                           lateral_accel_g);

  const double u_bar = mean_or_zero(s.speed_history);
  const double theta_bar = mean_or_zero(s.theta_history);
  const double p_bar = mean_or_zero(s.p_history);
  const double delta_dot_bar = mean_or_zero(s.delta_dot_history);

  const double inner =
      config_.INTENT_K_THETA *
          (safe_ratio(theta_bar, config_.INTENT_THETA_REF_DEG) +
           config_.INTENT_K_DELTA_THETA *
               safe_ratio(s.delta_theta_deg, config_.INTENT_DELTA_THETA_REF_DEG)) +
      config_.INTENT_K_P * safe_ratio(p_bar, config_.INTENT_P_REF_DEG_S) +
      config_.INTENT_K_DELTA_DOT *
          safe_ratio(delta_dot_bar, config_.INTENT_DELTA_DOT_REF_DEG_S) +
      config_.INTENT_K_F *
          safe_ratio(s.integral_deg_s, config_.INTENT_ROLL_INT_REF_DEG_S);
  const double gain =
      1.0 + config_.INTENT_LAMBDA * safe_ratio(std::abs(u_bar), config_.INTENT_U_REF);
  s.raw_intent_value = gain * inner;

  const double unfiltered_u_bar = mean_or_zero(s.unfiltered_speed_history);
  const double unfiltered_theta_bar = mean_or_zero(s.unfiltered_theta_history);
  const double unfiltered_p_bar = mean_or_zero(s.unfiltered_p_history);
  const double unfiltered_delta_dot_bar =
      mean_or_zero(s.unfiltered_delta_dot_history);
  const double unfiltered_inner =
      config_.INTENT_K_THETA *
          (safe_ratio(unfiltered_theta_bar, config_.INTENT_THETA_REF_DEG) +
           config_.INTENT_K_DELTA_THETA *
               safe_ratio(s.unfiltered_delta_theta_deg,
                          config_.INTENT_DELTA_THETA_REF_DEG)) +
      config_.INTENT_K_P *
          safe_ratio(unfiltered_p_bar, config_.INTENT_P_REF_DEG_S) +
      config_.INTENT_K_DELTA_DOT *
          safe_ratio(unfiltered_delta_dot_bar,
                     config_.INTENT_DELTA_DOT_REF_DEG_S) +
      config_.INTENT_K_F *
          safe_ratio(s.unfiltered_integral_deg_s,
                     config_.INTENT_ROLL_INT_REF_DEG_S);
  const double unfiltered_gain =
      1.0 + config_.INTENT_LAMBDA *
                safe_ratio(std::abs(unfiltered_u_bar), config_.INTENT_U_REF);
  s.unfiltered_raw_intent_value = unfiltered_gain * unfiltered_inner;
  s.unfiltered_intent_value = s.unfiltered_raw_intent_value;

  if (config_.INTENT_PUBLISH_ZERO_FOR_NATURAL && !s.is_human_disturbance)
  {
    s.intent_value = 0.0;
  }
  else
  {
    s.intent_value = s.raw_intent_value;
  }

  update_intent_integral(now_sec);
  update_intent_target_heading(current_heading_rad, now_sec, dt);
  publish_intent_outputs();
}

}  // namespace balance_assist_controller
