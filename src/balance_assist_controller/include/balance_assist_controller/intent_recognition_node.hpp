#ifndef BALANCE_ASSIST_CONTROLLER__INTENT_RECOGNITION_NODE_HPP_
#define BALANCE_ASSIST_CONTROLLER__INTENT_RECOGNITION_NODE_HPP_

#include <ctime>
#include <deque>
#include <memory>
#include <string>
#include <utility>

#include <can_msgs/msg/intent_input.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "balance_assist_controller/balance_controller.hpp"

namespace balance_assist_controller
{

class IntentRecognitionNode : public rclcpp::Node
{
public:
  IntentRecognitionNode();

private:
  struct IntentClassifierSample
  {
    double time_sec = 0.0;
    double roll_deg = 0.0;
    double roll_rate_deg_s = 0.0;
    double yaw_rate_deg_s = 0.0;
    double lateral_accel_g = 0.0;
  };

  struct IntentRecognitionState
  {
    bool was_enabled = false;
    bool target_heading_valid = false;
    double target_heading_rad = 0.0;
    double previous_target_heading_time_sec = 0.0;
    bool previous_roll_valid = false;
    double previous_roll_deg = 0.0;
    double integral_deg_s = 0.0;
    double derivative_deg_s = 0.0;
    double delta_theta_deg = 0.0;
    double delta_dot_deg_s = 0.0;
    double raw_intent_value = 0.0;
    double intent_value = 0.0;
    bool previous_unfiltered_roll_valid = false;
    double previous_unfiltered_roll_deg = 0.0;
    double unfiltered_delta_theta_deg = 0.0;
    double unfiltered_integral_deg_s = 0.0;
    double unfiltered_raw_intent_value = 0.0;
    double unfiltered_intent_value = 0.0;
    bool previous_intent_valid = false;
    double previous_intent_value = 0.0;
    double previous_intent_time_sec = 0.0;
    bool filter_initialized = false;
    double filtered_roll_deg = 0.0;
    double filtered_roll_rate_deg_s = 0.0;
    double filtered_delta_dot_deg_s = 0.0;
    double human_disturbance_score = 0.0;
    bool is_human_disturbance = false;
    bool classifier_first_sample_valid = false;
    double classifier_first_sample_time_sec = 0.0;
    std::deque<double> speed_history;
    std::deque<double> theta_history;
    std::deque<double> p_history;
    std::deque<double> delta_dot_history;
    std::deque<double> unfiltered_speed_history;
    std::deque<double> unfiltered_theta_history;
    std::deque<double> unfiltered_p_history;
    std::deque<double> unfiltered_delta_dot_history;
    std::deque<std::pair<double, double>> unfiltered_roll_window_samples;
    std::deque<std::pair<double, double>> roll_window_samples;
    std::deque<IntentClassifierSample> classifier_samples;
  };

  void intent_input_callback(const can_msgs::msg::IntentInput::SharedPtr msg);
  void parameter_reload_callback(const std_msgs::msg::Empty::SharedPtr msg);
  void periodic_param_check();
  void reload_parameters_from_file();
  void reset_intent_integral_callback(
      const std_srvs::srv::Trigger::Request::SharedPtr request,
      std_srvs::srv::Trigger::Response::SharedPtr response);
  void update_intent_recognition(const RobotState& state, double dt,
                                 double lateral_accel_g);
  void reset_intent_recognition_state(bool publish_zero);
  void update_intent_disturbance_classification(double now_sec, double roll_deg,
                                                double yaw_rate_deg_s,
                                                double lateral_accel_g);
  double compute_intent_window_integral() const;
  void update_intent_integral(double now_sec);
  void update_intent_target_heading(double current_heading_rad, double now_sec,
                                    double dt);
  void publish_intent_outputs();
  double normalize_angle(double angle) const;

  ControlConfig config_;
  std::string param_file_path_;
  std::time_t last_param_file_modified_time_ = 0;
  double sim_time_ = 0.0;
  IntentRecognitionState intent_recognition_state_;
  double intent_integral_value_ = 0.0;

  rclcpp::Subscription<can_msgs::msg::IntentInput>::SharedPtr intent_input_subscriber_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr parameter_reload_subscriber_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr intent_value_publisher_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr intent_unfiltered_value_publisher_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr intent_integral_publisher_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr intent_target_heading_publisher_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_intent_integral_service_;
  rclcpp::TimerBase::SharedPtr param_reload_timer_;
};

}  // namespace balance_assist_controller

#endif  // BALANCE_ASSIST_CONTROLLER__INTENT_RECOGNITION_NODE_HPP_
