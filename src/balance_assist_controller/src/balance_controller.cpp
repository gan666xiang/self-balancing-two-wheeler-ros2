#include "balance_assist_controller/balance_controller.hpp"
#include "vehicle_vy_observer.hpp"
#include "pure_eps_bench.hpp"
#include "online_roll_model.hpp"
#include <cmath>
#include <algorithm>
#include <cstring>
#include <string>
#include <cctype>
#include <iterator>
#include <vector>
#include <ctime>
#include <numeric>
#include <stdexcept>
#include <limits>
#include <utility>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <unsupported/Eigen/MatrixFunctions>
//参数文件
#include <yaml-cpp/yaml.h>
#include <fstream>
#include <filesystem>
#include <sys/stat.h>
#include <ament_index_cpp/get_package_share_directory.hpp>
//pygame
#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/trigger.hpp"  // 预定义的触发服务
using namespace Eigen;

namespace balance_assist_controller
{
namespace
{
constexpr double kRadToDeg = 180.0 / M_PI;
constexpr double kDegToRad = M_PI / 180.0;
constexpr double kGravity = 9.81;

}  // namespace

  double BalanceController::F_50ms = 0.0;
  int BalanceController::N_50ms = 0;

BalanceController::BalanceController() :

Node("balance_controller"),
prev_phi_(0.0),                       // 初始化 prev_phi_ 为 0.0
prev_theta_(0.0),                     // 初始化 prev_theta_ 为 0.0
prev_time_(this->now()),               // 初始化 prev_time_ 为当前时间
first_update_(true)                    // 初始化 first_update_ 为 true
{
  // 记录控制器构造开始时间
  auto controller_construct_start = std::chrono::steady_clock::now();
  auto wall_time = std::chrono::system_clock::now();
  auto creation_time = std::chrono::system_clock::to_time_t(wall_time);

  const auto package_share_directory =
      ament_index_cpp::get_package_share_directory("balance_assist_controller");
  param_file_path_ = package_share_directory + "/config/controller_params.yaml";

  // 允许通过ROS参数覆盖路径
  this->declare_parameter<std::string>("param_file_path", param_file_path_);
  param_file_path_ = this->get_parameter("param_file_path").as_string();
  config_.param_file_path = param_file_path_;

  // 初始化文件修改时间
  struct stat file_stat;
  if (stat(param_file_path_.c_str(), &file_stat) == 0) {
      last_param_file_modified_time_ = file_stat.st_mtime;
  } else {
      last_param_file_modified_time_ = 0;
      RCLCPP_WARN(this->get_logger(), "Parameter file does not exist: %s", param_file_path_.c_str());
  }

  if (!std::filesystem::exists(param_file_path_)) {
      RCLCPP_ERROR(this->get_logger(), "Parameter file does not exist: %s", param_file_path_.c_str());
      RCLCPP_ERROR(this->get_logger(), "Controller startup requires a valid parameter file.");
  }

  // 加载初始参数
  config_.load_from_file(param_file_path_);
  this->declare_parameter<double>("target_phi", config_.TARGET_PHI);
  this->declare_parameter<std::string>(
      "phi_reference_mode", config_.PHI_REFERENCE_MODE);
  this->declare_parameter<std::string>(
      "vehicle_state_source", config_.VEHICLE_STATE_SOURCE);
  this->declare_parameter<std::string>(
      "drive_motor_control_mode", config_.DRIVE_MOTOR_CONTROL_MODE);
  this->declare_parameter<bool>(
      "rear_motor_enabled", config_.REAR_MOTOR_ENABLED);
  this->declare_parameter<double>(
      "rear_motor_torque_scale", config_.REAR_MOTOR_TORQUE_SCALE);
  this->declare_parameter<double>(
      "rear_motor_static_friction_torque", config_.REAR_MOTOR_STATIC_FRICTION_TORQUE);
  this->declare_parameter<std::string>(
      "can3_sensor_mode", config_.CAN3_SENSOR_MODE);
  this->declare_parameter<bool>(
      "intent_control_enabled", config_.INTENT_CONTROL_ENABLED);
  config_.TARGET_PHI = this->get_parameter("target_phi").as_double();
  config_.PHI_REFERENCE_MODE =
      this->get_parameter("phi_reference_mode").as_string();
  set_vehicle_state_source(this->get_parameter("vehicle_state_source").as_string());
  config_.DRIVE_MOTOR_CONTROL_MODE =
      this->get_parameter("drive_motor_control_mode").as_string();
  config_.REAR_MOTOR_ENABLED =
      this->get_parameter("rear_motor_enabled").as_bool();
  config_.REAR_MOTOR_TORQUE_SCALE =
      this->get_parameter("rear_motor_torque_scale").as_double();
  config_.REAR_MOTOR_STATIC_FRICTION_TORQUE =
      std::abs(this->get_parameter("rear_motor_static_friction_torque").as_double());
  config_.CAN3_SENSOR_MODE =
      this->get_parameter("can3_sensor_mode").as_string();
  config_.INTENT_CONTROL_ENABLED =
      this->get_parameter("intent_control_enabled").as_bool();
  on_set_parameters_callback_handle_ = this->add_on_set_parameters_callback(
      std::bind(&BalanceController::parameters_callback, this, std::placeholders::_1));

  if (declare_parameter<bool>("pure_mpc_eps_bench",false)) {
    if (!std::filesystem::exists(param_file_path_) ||
        config_.TARGET_SPEED!=0 || config_.INITIAL_TARGET_SPEED!=0 || config_.FINAL_TARGET_SPEED!=0)
      throw std::invalid_argument("Pure EPS bench requires a zero-speed configuration");
    pure_bench_=std::make_unique<PureEpsBench>(eso_tcn_roll::Parameters{
      config_.MASS,config_.GRAVITY,config_.MODEL_H,config_.MODEL_I_XX,config_.MODEL_L_F,
      config_.MODEL_L_R,config_.MODEL_C_ALPHA_F,config_.MODEL_C_ALPHA_F,0.3,
      config_.SAFETY_MAX_SPEED_MPS,config_.SAFETY_MAX_ROLL_DEG*kDegToRad,config_.MAX_STEER});
    RCLCPP_INFO(get_logger(),"Pure MPC stationary EPS test: both traction drives inhibited");
  }
  configure_roll_model();
  // 创建参数重载定时器
  param_reload_timer_ = this->create_wall_timer(
      std::chrono::seconds(1),
      std::bind(&BalanceController::periodic_param_check, this));
  //参数文件

  // // 初始化θ积分扩展状态LQR权重矩阵
  // // 注意：这里会覆盖 YAML 中读取的 LQR 参数，调试时先禁用
  // config_.LQR_Q_THETA_INTEGRAL.setZero();
  // config_.LQR_Q_THETA_INTEGRAL(0, 0) = 20000.0;  // θ权重 - 增加以提高对侧倾角的敏感度
  // config_.LQR_Q_THETA_INTEGRAL(1, 1) = 1500.0;   // p权重 - 保持不变
  // config_.LQR_Q_THETA_INTEGRAL(2, 2) = 10.0;    // u权重 - 保持不变
  // config_.LQR_Q_THETA_INTEGRAL(3, 3) = 1200.0;   // z权重 (θ积分) - 增加以提高积分作用

  // config_.LQR_R_THETA_INTEGRAL.setZero();
  // config_.LQR_R_THETA_INTEGRAL(0, 0) = 0.3;     // F_xf权重 - 保持不变
  // config_.LQR_R_THETA_INTEGRAL(1, 1) = 15.0;    // δ权重 - 减小以允许更大的转向角调整

  // 根据已加载的 YAML 参数初始化车辆几何参数，不再使用硬编码覆盖。
  sync_vehicle_params_from_config();


  // 初始化时间
  start_time_ = std::chrono::steady_clock::now();

  // 初始化控制器
  init_controllers();

  // 记录订阅者创建时间
  auto subscription_start = std::chrono::steady_clock::now();
  // RCLCPP_INFO(this->get_logger(), "开始创建ROS2订阅者和发布者...");

  // 创建订阅者
  imu_data_subscriber_ = this->create_subscription<can_msgs::msg::Imudata>(
    "imu_data", 10,
    std::bind(&BalanceController::imu_data_callback, this, std::placeholders::_1));

//   euler_data_subscriber_ = this->create_subscription<geometry_msgs::msg::Vector3Stamped>(
//     "imu/euler", 10,
//     std::bind(&BalanceController::euler_data_callback, this, std::placeholders::_1));

  eps_feedback_subscriber_ = this->create_subscription<can_msgs::msg::Epsvcu>(
    "eps/data", 10,
    std::bind(&BalanceController::eps_feedback_callback, this, std::placeholders::_1));
  mcu_feedback_subscriber_ = this->create_subscription<can_msgs::msg::Mcuvcu>(
    "mcu/data", 10,
    std::bind(&BalanceController::mcu_feedback_callback, this, std::placeholders::_1));
  rear_wheel_rpm_subscriber_ = this->create_subscription<std_msgs::msg::Float64>(
    "rear_wheel_rpm", 10,
    std::bind(&BalanceController::rear_wheel_rpm_callback, this, std::placeholders::_1));

  // 添加INS数据订阅者
  ins_data_subscriber_ = this->create_subscription<can_msgs::msg::Insdata>(
    "ins_data", 10,
    std::bind(&BalanceController::ins_data_callback, this, std::placeholders::_1));


  auto subscription_end = std::chrono::steady_clock::now();
  auto subscription_duration = std::chrono::duration_cast<std::chrono::milliseconds>(
      subscription_end - subscription_start);
  // RCLCPP_INFO(this->get_logger(), "ROS2订阅者和发布者创建完成，耗时: %ld ms",
  // subscription_duration.count());

  // 创建控制定时器 (100Hz)
  RCLCPP_INFO(this->get_logger(), "创建控制定时器 (100Hz, 10ms周期)...");
  control_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(10),  // 10ms对应100Hz
      std::bind(&BalanceController::control_timer_callback, this));

  // IMU到base_link的位置偏移 (从URDF文件获取)
  imu_to_base_offset_ = { 0.28727, -0.07058, 0.0199 };

  // 初始化变量
  previous_angular_velocity_ = { 0.0, 0.0, 0.0 };
  previous_time_ = this->get_clock()->now();

  auto controller_construct_end = std::chrono::steady_clock::now();
  auto construct_duration = std::chrono::duration_cast<std::chrono::milliseconds>(
      controller_construct_end - controller_construct_start);


  // 创建VCU控制指令发布者
  motor_commands_publisher_ =
    this->create_publisher<can_msgs::msg::Motorcommands>(
        "motorcommands", 10);
  robot_state_publisher_ = this->create_publisher<can_msgs::msg::RobotState>("robot_state", 10);
  RCLCPP_INFO(this->get_logger(), "已创建电机命令发布者: motorcommands\n 已创建机器人状态发布者: robot_state\n");

  intent_input_publisher_ =
    this->create_publisher<can_msgs::msg::IntentInput>("intent_input", 10);
  target_heading_subscriber_ =
    this->create_subscription<std_msgs::msg::Float64>(
        config_.INTENT_TARGET_HEADING_TOPIC, 10,
        std::bind(&BalanceController::target_heading_callback, this,
                  std::placeholders::_1));
  parameter_reload_publisher_ =
    this->create_publisher<std_msgs::msg::Empty>(
        "controller_params_reloaded", rclcpp::QoS(1).reliable());

  adrc_test_publisher_ =
    this->create_publisher<can_msgs::msg::AdrcTest>("adrc_test_data", 10);
  RCLCPP_INFO(this->get_logger(), "已创建ADRC测试数据发布者: adrc_test_data");

  // 发布ESO爬行状态数据
  eso_creep_publisher_ =
    this->create_publisher<can_msgs::msg::AdrcTest>("eso_creep_data", 10);
  RCLCPP_INFO(this->get_logger(), "已创建ESO爬行状态数据发布者: eso_creep_data");

  adaptive_adrc_publisher_ =
    this->create_publisher<can_msgs::msg::AdaptiveAdrcData>("adaptive_adrc_data", 10);
  RCLCPP_INFO(this->get_logger(), "已创建自适应ADRC诊断数据发布者: adaptive_adrc_data");

  // 发布二阶ADRC ESO观测结果
  second_order_eso_publisher_ =
    this->create_publisher<can_msgs::msg::AdrcTest>("second_order_eso_data", 10);
  RCLCPP_INFO(this->get_logger(), "已创建二阶ADRC ESO观测结果发布者: second_order_eso_data");

  // 发布MPC-ESO扰动估计（f_p_hat/f_u_hat）
  mpc_eso_estimate_publisher_ =
    this->create_publisher<can_msgs::msg::MpcEsoEstimate>("mpc_eso_estimate", 10);
  RCLCPP_INFO(this->get_logger(), "已创建MPC-ESO扰动估计发布者: mpc_eso_estimate");

  // 发布MPC-ESO在预测时域内使用的扰动序列（2 x N）
  mpc_eso_sequence_publisher_ =
    this->create_publisher<can_msgs::msg::MpcEsoPrediction>("mpc_eso_prediction_sequence", 10);
  RCLCPP_INFO(this->get_logger(), "已创建MPC-ESO扰动序列发布者: mpc_eso_prediction_sequence");

  // 创建重载参数服务
  param_reload_service_ = this->create_service<std_srvs::srv::Trigger>(
      "reload_controller_params",
      std::bind(&BalanceController::param_reload_service_callback, this,
                  std::placeholders::_1, std::placeholders::_2));

  RCLCPP_INFO(this->get_logger(), "参数重载服务已创建: /reload_controller_params");
}

BalanceController::~BalanceController() = default;

void BalanceController::sync_vehicle_params_from_config()
{
  if (!vy_observer_ || config_.WHEEL_RADIUS != vehicle_params_.WHEEL_RADIUS ||
      config_.MODEL_L_F != vehicle_params_.L_F || config_.MODEL_L_R != vehicle_params_.L_R) {
    vy_observer_ = std::make_unique<VehicleVyObserver>(
        config_.WHEEL_RADIUS, config_.MODEL_L_F, config_.MODEL_L_R);
  }
  vehicle_params_.L_F = config_.MODEL_L_F;
  vehicle_params_.L_R = config_.MODEL_L_R;
  vehicle_params_.WHEEL_BASE = vehicle_params_.L_F + vehicle_params_.L_R;
  vehicle_params_.WHEEL_RADIUS = config_.WHEEL_RADIUS;
  RCLCPP_INFO(
      this->get_logger(),
      "车辆参数使用 YAML: L_F=%.5f m, L_R=%.5f m, WHEEL_BASE=%.5f m, WHEEL_RADIUS=%.5f m",
      vehicle_params_.L_F, vehicle_params_.L_R,
      vehicle_params_.WHEEL_BASE, vehicle_params_.WHEEL_RADIUS);
}
//参数文件
bool BalanceController::set_vehicle_state_source(const std::string& source)
{
  std::string normalized = source;
  std::transform(normalized.begin(), normalized.end(), normalized.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });

  VehicleStateSource new_source;
  if (normalized == "ins") {
    new_source = VehicleStateSource::INS;
  } else if (normalized == "imu") {
    new_source = VehicleStateSource::IMU;
  } else {
    RCLCPP_ERROR(this->get_logger(),
                 "vehicle_state_source参数无效: %s，可选值为 ins 或 imu",
                 source.c_str());
    return false;
  }

  const bool changed = (new_source != vehicle_state_source_);
  vehicle_state_source_ = new_source;
  config_.VEHICLE_STATE_SOURCE = normalized;

  if (changed) {
    robot_state_.v = 0.0;
    vy_observer_.reset();
    sync_vehicle_params_from_config();
    control_states_.first_run = true;
    control_states_.phi_initialized = false;
    RCLCPP_INFO(this->get_logger(), "车辆状态数据源切换为: %s",
                vehicle_state_source_name());
  }

  return true;
}

bool BalanceController::is_active_vehicle_state_source(VehicleStateSource source) const
{
  return vehicle_state_source_ == source;
}

bool BalanceController::uses_creep_wheel_odometry() const
{
  return config_.TILT_FULL_CTRL_MODE == "TILT_S_ADRC_CREEP";
}

bool BalanceController::has_active_vehicle_state_data() const
{
  if (vehicle_state_source_ == VehicleStateSource::INS) {
    return ins_data_received_;
  }
  return imu_data_received_;
}

const char* BalanceController::vehicle_state_source_name() const
{
  return vehicle_state_source_ == VehicleStateSource::INS ? "ins" : "imu";
}

// 目标航向角策略切换
double BalanceController::get_heading_reference(const RobotState& state)
{
  if (!control_states_.phi_initialized) {
    control_states_.initial_phi = normalize_angle(state.phi);
    control_states_.phi_initialized = true;
    RCLCPP_INFO(this->get_logger(), "记录初始航向角为: %.6f rad (%.2f deg)",
                control_states_.initial_phi,
                control_states_.initial_phi * 180.0 / M_PI);
  }

  const double target_age_sec =
      get_time_seconds() - target_heading_receive_time_sec_;
  if (config_.INTENT_CONTROL_ENABLED &&
      config_.INTENT_TARGET_HEADING_ENABLED &&
      target_heading_valid_ &&
      target_age_sec >= 0.0 &&
      target_age_sec <= config_.TARGET_HEADING_TIMEOUT_SEC) {
    return normalize_angle(target_heading_rad_);
  }

  if (config_.PHI_REFERENCE_MODE == "target_phi") {
    return normalize_angle(config_.TARGET_PHI);
  }

  return normalize_angle(control_states_.initial_phi);
}

void BalanceController::target_heading_callback(
    const std_msgs::msg::Float64::SharedPtr msg)
{
  if (!std::isfinite(msg->data))
  {
    RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "忽略意图识别节点发布的非法目标航向");
    return;
  }

  target_heading_rad_ = normalize_angle(msg->data);
  target_heading_receive_time_sec_ = get_time_seconds();
  target_heading_valid_ = true;
}

void BalanceController::publish_intent_input(
    const RobotState& state, double dt)
{
  if (!intent_input_publisher_)
  {
    return;
  }

  can_msgs::msg::IntentInput msg;
  msg.stamp = now();
  msg.dt = dt;
  msg.sim_time = control_states_.sim_time;
  msg.u = state.u;
  msg.v = state.v;
  msg.r = state.r;
  msg.phi = state.phi;
  msg.theta = state.theta;
  msg.p = state.p;
  msg.x = state.x;
  msg.y = state.y;
  msg.delta = state.delta;
  msg.p_delta = state.p_delta;
  msg.f_xf = state.F_xf;
  msg.lateral_accel_g =
      std::abs(base_link_state_.linear_acceleration[1]) / kGravity;
  intent_input_publisher_->publish(msg);
}

void BalanceController::notify_parameter_reload()
{
  configure_roll_model();
  if (parameter_reload_publisher_)
  {
    parameter_reload_publisher_->publish(std_msgs::msg::Empty());
  }
}

void BalanceController::imu_data_callback(const can_msgs::msg::Imudata::SharedPtr msg)
{
  // 记录首次IMU数据接收时间
  static bool first_imu_data_received = false;
  if (!first_imu_data_received)
  {
    auto wall_time = std::chrono::system_clock::now();
    auto time_t = std::chrono::system_clock::to_time_t(wall_time);
    RCLCPP_INFO(this->get_logger(), "=== 首次接收IMU数据 ===");
    RCLCPP_INFO(this->get_logger(), "IMU数据首次接收时间: %s", std::ctime(&time_t));
    first_imu_data_received = true;
  }

  imu_data_received_ = true;

  // 更新base_link状态中的角速度和线性加速度，假设解析节点已经进行过坐标变换
  base_link_state_.angular_velocity = {
    msg->gyro_x,
    msg->gyro_y,
    msg->gyro_z
  };

  base_link_state_.linear_acceleration = {
    msg->accel_x,
    msg->accel_y,
    msg->accel_z
  };

  const rclcpp::Time current_ros_time = this->get_clock()->now();
  const double new_theta = -msg->roll * M_PI / 180.0;
  const double new_phi = msg->yaw * M_PI / 180.0;

  imu_intent_state_.theta = new_theta;
  imu_intent_state_.phi = new_phi;
  imu_intent_state_.p = -msg->gyro_x;
  imu_intent_state_.r = msg->gyro_z;
  imu_intent_state_received_ = true;

  if (!is_active_vehicle_state_source(VehicleStateSource::IMU)) {
    return;
  }

  if (pure_bench_) {
    auto& bench=*pure_bench_;
    bench.imu_ns=rclcpp::Time(msg->header.stamp).nanoseconds();
    bench.pitch=msg->pitch*kDegToRad;
    bench.p=-msg->gyro_x;
    bench.r=msg->gyro_z;
  }
  roll_imu_ns_ = rclcpp::Time(msg->header.stamp).nanoseconds();
  vy_observer_->imu(*msg, rclcpp::Time(msg->header.stamp).nanoseconds(), current_ros_time.nanoseconds());
  robot_state_.theta = new_theta;
  robot_state_.phi = new_phi;
  robot_state_.p = -msg->gyro_x;
  robot_state_.r = msg->gyro_z;

  prev_theta_ = robot_state_.theta;
  prev_phi_ = robot_state_.phi;
  prev_time_ = current_ros_time;

  static int consecutive_large_angle_count = 0;
  const int CONSECUTIVE_THRESHOLD = 50;
  const double ANGLE_THRESHOLD = config_.SAFETY_MAX_ROLL_DEG;

  if (config_.EXPERIMENT_SAFETY_ENABLED && std::abs(msg->roll) > ANGLE_THRESHOLD) {
    consecutive_large_angle_count++;
    if (consecutive_large_angle_count >= CONSECUTIVE_THRESHOLD) {
      vehicle_is_falling_ = true;
      RCLCPP_ERROR_THROTTLE(this->get_logger(), *get_clock(), 1000,
                            "实验安全保护触发: IMU侧倾角 %.2f deg 超过阈值 %.2f deg",
                            msg->roll, ANGLE_THRESHOLD);
    }
  } else {
    consecutive_large_angle_count = 0;
  }
}

void BalanceController::ins_data_callback(const can_msgs::msg::Insdata::SharedPtr msg)
{
  // 记录首次INS数据接收时间
  static bool ins_data_received = false;
  static int callback_count = 0;
  static std::chrono::steady_clock::time_point last_callback_time = std::chrono::steady_clock::now();
  callback_count++;
  if (!ins_data_received)
  {
    auto wall_time = std::chrono::system_clock::now();
    auto time_t = std::chrono::system_clock::to_time_t(wall_time);
    RCLCPP_INFO(this->get_logger(), "=== 首次接收INS数据 ===");
    RCLCPP_INFO(this->get_logger(), "INS数据首次接收时间: %s", std::ctime(&time_t));
    ins_data_received = true;
  }

  ins_data_received_ = true;

  if (!is_active_vehicle_state_source(VehicleStateSource::INS)) {
    return;
  }

  //使用std::chrono获取更精确的时间
  auto current_callback_time = std::chrono::steady_clock::now();
  std::chrono::duration<double> callback_time_diff = current_callback_time - last_callback_time;
  double steady_time_diff = callback_time_diff.count();

  // 获取ROS时间用于诊断
  rclcpp::Time current_ros_time = this->get_clock()->now();
  double ros_time_diff = (current_ros_time - prev_time_).seconds();

  // 使用ROS时间差更新
  const double dt = ros_time_diff;  // 使用ROS时间差更新

  // 直接从INS数据更新车辆状态
  // INS通常使用导航坐标系，与坐标系车身坐标系有所不同
  double new_theta = -msg->angleroll * M_PI / 180.0;    // 侧倾角 (转换为弧度)
  double new_phi = msg->angleheading * M_PI / 180.0;   // 航向角 (转换为弧度)

  // // 打印角度值用于诊断
  // RCLCPP_DEBUG(this->get_logger(), "角度诊断 - prev_theta: %.6f, new_theta: %.6f, prev_phi: %.6f, new_phi: %.6f",
  //              prev_theta_, new_theta, prev_phi_, new_phi);

  robot_state_.p = -msg->angratey * M_PI / 180.0;  // 侧倾角速度 (roll rate)
  robot_state_.r = msg->angratez * M_PI / 180.0;  // 偏航角速度 (yaw rate)

  // // 打印角速度计算结果
  // RCLCPP_DEBUG(this->get_logger(), "角速度计算 - p: %.6f, r: %.6f", robot_state_.p, robot_state_.r);

  // 更新角度值
  robot_state_.theta = new_theta;
  robot_state_.phi = new_phi;

  // 保存当前值供下次计算使用
  prev_theta_ = robot_state_.theta;
  prev_phi_ = robot_state_.phi;
  prev_time_ = current_ros_time;
  last_callback_time = current_callback_time;

  // 从ENU坐标系转换到车辆本体坐标系
  // 纵向速度（前进方向）
  robot_state_.u = msg->veln * cos(robot_state_.phi) + msg->vele * sin(robot_state_.phi);

  // 横向速度（左侧方向）
  robot_state_.v = -msg->veln * sin(robot_state_.phi) + msg->vele * cos(robot_state_.phi);

  // 位置信息
  robot_state_.x = msg->poslon;  // 经度作为x位置
  robot_state_.y = msg->poslat;  // 纬度作为y位置

//   // 打印INS数据信息
//   RCLCPP_INFO_THROTTLE(this->get_logger(), *get_clock(), 2000,
//                       "INS数据 - 侧倾角: %.2f°, 侧倾角速度: %.2f °/s, 航向角: %.2f°, "
//                       "偏航角速度: %.2f °/s, 速度: [%.2f, %.2f] m/s",
//                       msg->angleroll, msg->angratex, msg->angleheading, msg->angratez,
//                       msg->vele, msg->veln);

  // 车辆倾倒检测
  static int consecutive_large_angle_count = 0; // 计数器
  const int CONSECUTIVE_THRESHOLD = 50; // 倾倒判定计数阈值
  const double ANGLE_THRESHOLD = config_.SAFETY_MAX_ROLL_DEG; // 倾倒判定角

  if (config_.EXPERIMENT_SAFETY_ENABLED && std::abs(msg->angleroll) > ANGLE_THRESHOLD) {
    consecutive_large_angle_count++;
    if (consecutive_large_angle_count >= CONSECUTIVE_THRESHOLD) {
      vehicle_is_falling_ = true; //倾倒保护
      RCLCPP_ERROR_THROTTLE(this->get_logger(), *get_clock(), 1000,
                            "实验安全保护触发: INS侧倾角 %.2f deg 超过阈值 %.2f deg",
                            msg->angleroll, ANGLE_THRESHOLD);
    //   RCLCPP_WARN(this->get_logger(), "检测到车辆连续%d次侧倾角大于%.1f度，当前角度: %.2f度，判定车辆倾倒",
    //              consecutive_large_angle_count, ANGLE_THRESHOLD, msg->angleroll);
    }
  } else {
    consecutive_large_angle_count = 0; // 重置计数器
  }
}

void BalanceController::eps_feedback_callback(const can_msgs::msg::Epsvcu::SharedPtr msg)
{
  static bool eps_data_received = false;
  if (!eps_data_received)
  {
    auto wall_time = std::chrono::system_clock::now();
    auto time_t = std::chrono::system_clock::to_time_t(wall_time);
    RCLCPP_INFO(this->get_logger(), "=== 首次接收 EPS 数据 (eps/data) ===");
    RCLCPP_INFO(this->get_logger(), "EPS 数据首次接收时间: %s", std::ctime(&time_t));
    eps_data_received = true;
  }

  if (pure_bench_) {
    const auto stamp=rclcpp::Time(msg->header.stamp).nanoseconds();
    auto& b=*pure_bench_;
    if (stamp!=b.eps_ns) b.rate_ready=b.eps_ns>0 && stamp>b.eps_ns && stamp-b.eps_ns<=20000000;
    b.eps_ns=stamp;
  }
  roll_eps_ns_ = rclcpp::Time(msg->header.stamp).nanoseconds();
  cached_eps_actual_angle_ = msg->eps_actual_angle;
  robot_state_.delta = msg->eps_actual_angle;

  static double prev_delta = 0.0;
  static rclcpp::Time prev_time = this->get_clock()->now();

  rclcpp::Time current_time = this->get_clock()->now();
  if (is_active_vehicle_state_source(VehicleStateSource::IMU)) {
    vy_observer_->steering(msg->eps_actual_angle, rclcpp::Time(msg->header.stamp).nanoseconds(),
                           current_time.nanoseconds());
  }
  double dt = (current_time - prev_time).seconds();

  if (dt > 0.0 && dt < 0.1) {
    robot_state_.p_delta = (msg->eps_actual_angle - prev_delta) / dt;
    imu_intent_state_.p_delta = robot_state_.p_delta;
  }

  imu_intent_state_.delta = msg->eps_actual_angle;

  prev_delta = msg->eps_actual_angle;
  prev_time = current_time;
}

void BalanceController::mcu_feedback_callback(const can_msgs::msg::Mcuvcu::SharedPtr msg)
{
  static bool mcu_data_received = false;
  if (!mcu_data_received)
  {
    auto wall_time = std::chrono::system_clock::now();
    auto time_t = std::chrono::system_clock::to_time_t(wall_time);
    RCLCPP_INFO(this->get_logger(), "=== 首次接收 MCU 数据 (mcu/data) ===");
    RCLCPP_INFO(this->get_logger(), "MCU 数据首次接收时间: %s", std::ctime(&time_t));
    mcu_data_received = true;
  }

  const bool is_front_feedback = (msg->header.frame_id == "mcu_link");
  const bool is_rear_feedback = (msg->header.frame_id == "rear_mcu_link");

  if (is_front_feedback)
  {
    if (is_active_vehicle_state_source(VehicleStateSource::IMU)) {
      vy_observer_->front(msg->rwm_actual_rpm, msg->rwm_heartbeat,
                          rclcpp::Time(msg->header.stamp).nanoseconds(), now().nanoseconds());
    }
    cached_front_wheel_angular_vel_ =
        msg->rwm_actual_rpm * 2.0 * M_PI / 60.0;
    front_wheel_feedback_received_ = true;

    robot_state_.F_xf = msg->rwm_actual_torque / config_.WHEEL_RADIUS;
    imu_intent_state_.F_xf = robot_state_.F_xf;
  }
  else if (is_rear_feedback)
  {
    cached_rear_wheel_angular_vel_ =
        msg->rear_actual_rpm * 2.0 * M_PI / 60.0;
    mcu_roll_rpm_ = {static_cast<double>(msg->rear_actual_rpm), rclcpp::Time(msg->header.stamp).nanoseconds()};
    rear_wheel_feedback_received_ = true;
    // 旧 /mcu/data 仍作为兼容回退；运行新的 CAN 节点时，优先使用
    // /rear_wheel_rpm 提供的未取整浮点轮端转速。
    if (!precise_rear_rpm_received_) {
      odometry_.motor_rpm_raw = static_cast<double>(msg->rear_actual_rpm);
      odometry_.motor_rpm_signed = odometry_.motor_rpm_raw;
      if (std::abs(odometry_.motor_rpm_signed) < config_.MOTOR_RPM_DEADBAND) {
        odometry_.motor_rpm_signed = 0.0;
      }
      odometry_.motor_data_valid = true;
      odometry_.last_update_time = msg->header.stamp;
      if (odometry_.last_update_time.nanoseconds() == 0) {
        odometry_.last_update_time = this->get_clock()->now();
      }
      last_rear_rpm_time_sec_ = get_time_seconds();
    }
  }
  else
  {
    RCLCPP_WARN_THROTTLE(
        this->get_logger(), *get_clock(), 2000,
        "Unknown MCU feedback frame_id: '%s'", msg->header.frame_id.c_str());
    return;
  }

  wheel_speeds_data_.wheel_f_angular_vel = cached_front_wheel_angular_vel_;
  wheel_speeds_data_.wheel_r_angular_vel = cached_rear_wheel_angular_vel_;
  wheel_speeds_data_.wheel_f_angular_vel_valid = front_wheel_feedback_received_;
  wheel_speeds_data_.wheel_r_angular_vel_valid = rear_wheel_feedback_received_;
  wheel_speeds_data_.last_update_time = this->get_clock()->now();

  // EPS feedback is in degrees. Front wheel speed must be projected onto
  // the vehicle longitudinal axis; rear wheel speed is already longitudinal.
  const double front_steer_angle_rad = cached_eps_actual_angle_ * kDegToRad;
  const double front_longitudinal_speed =
      cached_front_wheel_angular_vel_ * config_.WHEEL_RADIUS *
      std::cos(front_steer_angle_rad);
  const double rear_longitudinal_speed =
      cached_rear_wheel_angular_vel_ * config_.WHEEL_RADIUS;
  const double longitudinal_speed =
      rear_wheel_feedback_received_ ? rear_longitudinal_speed
                                    : front_longitudinal_speed;

  // 直线模式保持原有的直接轮速估计；新增里程计只服务于原地蠕动模式。
  if (is_active_vehicle_state_source(VehicleStateSource::IMU) &&
      !uses_creep_wheel_odometry()) {
    robot_state_.u = longitudinal_speed;
  }

  imu_intent_state_.u = longitudinal_speed;
  imu_intent_state_.v = 0.0;

//   RCLCPP_INFO_THROTTLE(
//       this->get_logger(), *get_clock(), 2000,
//       "MCU/EPS数据 - 转向角: %.2f°, 前轮: %.2f rad/s, 后轮: %.2f rad/s, u: %.2f m/s",
//       cached_eps_actual_angle_, cached_front_wheel_angular_vel_,
//       cached_rear_wheel_angular_vel_, longitudinal_speed);
}

void BalanceController::rear_wheel_rpm_callback(
    const std_msgs::msg::Float64::SharedPtr msg)
{
  if (!std::isfinite(msg->data)) {
    return;
  }

  if (is_active_vehicle_state_source(VehicleStateSource::IMU)) {
    vy_observer_->rear(msg->data, now().nanoseconds());
  }
  precise_roll_rpm_ = {msg->data, now().nanoseconds()};
  if (pure_bench_) pure_bench_->rear_ns=now().nanoseconds();
  cached_rear_wheel_angular_vel_ = msg->data * 2.0 * M_PI / 60.0;
  if (!uses_creep_wheel_odometry()) {
    // 直线模式不进入新增的滤波、静止判定和位置估计链路。
    if (is_active_vehicle_state_source(VehicleStateSource::IMU)) {
      robot_state_.u = cached_rear_wheel_angular_vel_ * config_.WHEEL_RADIUS;
    }
    imu_intent_state_.u = cached_rear_wheel_angular_vel_ * config_.WHEEL_RADIUS;
    imu_intent_state_.v = 0.0;
    return;
  }

  precise_rear_rpm_received_ = true;
  imu_intent_state_.u = cached_rear_wheel_angular_vel_ * config_.WHEEL_RADIUS;
  odometry_.motor_rpm_raw = msg->data;
  odometry_.motor_rpm_signed = msg->data;
  if (std::abs(odometry_.motor_rpm_signed) < config_.MOTOR_RPM_DEADBAND) {
    odometry_.motor_rpm_signed = 0.0;
  }
  odometry_.motor_data_valid = true;
  last_rear_rpm_time_sec_ = get_time_seconds();
}

bool BalanceController::detect_vehicle_stationary() const
{
  const double accel_norm = std::sqrt(
      base_link_state_.linear_acceleration[0] * base_link_state_.linear_acceleration[0] +
      base_link_state_.linear_acceleration[1] * base_link_state_.linear_acceleration[1] +
      base_link_state_.linear_acceleration[2] * base_link_state_.linear_acceleration[2]);
  const bool rpm_low = std::abs(odometry_.motor_rpm_signed) <=
                       config_.STATIONARY_RPM_THRESHOLD;
  const bool gyro_low = std::abs(base_link_state_.angular_velocity[0]) <= config_.STATIONARY_GYRO_THRESHOLD &&
                        std::abs(base_link_state_.angular_velocity[1]) <= config_.STATIONARY_GYRO_THRESHOLD &&
                        std::abs(base_link_state_.angular_velocity[2]) <= config_.STATIONARY_GYRO_THRESHOLD;
  const bool accel_ok = std::abs(accel_norm - kGravity) <= config_.STATIONARY_ACCEL_THRESHOLD;
  return rpm_low && gyro_low && accel_ok;
}

void BalanceController::update_wheel_imu_odometry(double dt)
{
  if (!is_active_vehicle_state_source(VehicleStateSource::IMU)) {
    return;
  }

  const double now_sec = get_time_seconds();
  const bool rpm_fresh = odometry_.motor_data_valid &&
      last_rear_rpm_time_sec_ >= 0.0 &&
      (now_sec - last_rear_rpm_time_sec_) <= config_.MOTOR_DATA_TIMEOUT;
  if (!rpm_fresh) {
    odometry_.motor_data_valid = false;
    odometry_.stationary_detected = false;
    RCLCPP_WARN_THROTTLE(
        this->get_logger(), *get_clock(), 2000,
        "后轮RPM反馈超时，冻结IMU模式相对位置和自适应PI");
    robot_state_.u = odometry_.speed_estimate;
    robot_state_.x = odometry_.relative_position;
    return;
  }

  const double ratio = std::max(config_.DRIVE_GEAR_RATIO, 1.0e-9);
  odometry_.wheel_rpm = odometry_.motor_rpm_signed / ratio;
  odometry_.wheel_speed_raw = config_.DRIVE_RPM_SIGN * odometry_.wheel_rpm *
                              (2.0 * M_PI / 60.0) * config_.WHEEL_RADIUS;
  odometry_.wheel_speed_raw = clamp(odometry_.wheel_speed_raw,
                                    -config_.VELOCITY_ESTIMATE_LIMIT,
                                    config_.VELOCITY_ESTIMATE_LIMIT);

  const double alpha = dt / (std::max(config_.MOTOR_SPEED_FILTER_TAU, 0.0) + dt);
  odometry_.speed_estimate += alpha * (odometry_.wheel_speed_raw - odometry_.speed_estimate);
  odometry_.speed_estimate = clamp(odometry_.speed_estimate,
                                   -config_.VELOCITY_ESTIMATE_LIMIT,
                                   config_.VELOCITY_ESTIMATE_LIMIT);

  if (detect_vehicle_stationary()) {
    odometry_.stationary_time += dt;
  } else {
    odometry_.stationary_time = 0.0;
  }
  odometry_.stationary_detected = odometry_.stationary_time >= config_.STATIONARY_CONFIRM_TIME;
  if (odometry_.stationary_detected) {
    odometry_.speed_estimate = 0.0;
  } else {
    odometry_.relative_position += odometry_.speed_estimate * dt;
    odometry_.relative_position = clamp(odometry_.relative_position,
                                        -config_.RELATIVE_POSITION_LIMIT,
                                        config_.RELATIVE_POSITION_LIMIT);
  }

  robot_state_.u = odometry_.speed_estimate;
  robot_state_.x = odometry_.relative_position;
  imu_intent_state_.u = robot_state_.u;
  imu_intent_state_.v = 0.0;
}

void BalanceController::reset_relative_odometry()
{
  odometry_.relative_position = 0.0;
  odometry_.speed_estimate = 0.0;
  odometry_.wheel_speed_raw = 0.0;
  odometry_.stationary_time = 0.0;
  odometry_.stationary_detected = false;
  robot_state_.x = 0.0;
  if (is_active_vehicle_state_source(VehicleStateSource::IMU)) {
    robot_state_.u = 0.0;
  }
}

void BalanceController::update_roll_speed(int64_t tick) {
  const auto fresh = [tick](const RearRpmSample& sample) {
    return sample.stamp_ns > 0 && sample.stamp_ns <= tick && tick - sample.stamp_ns <= 100000000;
  };
  const auto& sample = fresh(precise_roll_rpm_) ? precise_roll_rpm_ : mcu_roll_rpm_;
  roll_rear_ns_ = fresh(sample) ? sample.stamp_ns : 0;
  if (roll_rear_ns_)
    robot_state_.u = sample.rpm * (2.0 * M_PI / 60.0) * config_.WHEEL_RADIUS;
}

void BalanceController::configure_roll_model() {
  online_roll_model_.reset();
  roll_tick_ns_ = 0;
  roll_command_valid_ = false;
  const bool use_heading = config_.TILT_FULL_CTRL_MODE == "ROLL_MPC" && config_.roll_heading_control_enabled;
  if (use_heading != roll_heading_active_) {
    control_states_.phi_initialized = false;
    control_states_.phi_pi_integral = 0.0;
    roll_heading_active_ = use_heading;
  }
  if (config_.TILT_FULL_CTRL_MODE == "ROLL_MPC") {
    online_roll_model_ = make_online_roll_model(config_);
    RCLCPP_INFO(get_logger(), "ROLL_MPC algorithm=%s heading_control=%s",
                config_.roll_mpc_algorithm.c_str(), roll_heading_active_ ? "on" : "off");
  }
}

double BalanceController::online_roll_step(const RobotState& state, double dt, double& theta_reference) {
  const auto tick = now().nanoseconds();
  const auto fresh = [tick](int64_t stamp) {
    return stamp > 0 && stamp <= tick && tick - stamp <= 100000000;
  };
  roll_command_valid_ = false;
  if (!is_active_vehicle_state_source(VehicleStateSource::IMU) ||
      !fresh(roll_imu_ns_) || !fresh(roll_eps_ns_) || !fresh(roll_rear_ns_)) {
    online_roll_model_->reset();
    roll_tick_ns_ = 0;
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "ROLL_MPC waiting for IMU, rear speed and EPS");
    return 0;
  }
  eso_tcn_roll::Input input{};
  if (roll_tick_ns_) {
    const auto elapsed_ns = tick - roll_tick_ns_;
    if (elapsed_ns > 0 && elapsed_ns <= 100000000)
      input.observer_dt = elapsed_ns * 1e-9;
    else
      online_roll_model_->reset();  // Clock rollback or a gap beyond the input freshness window.
  }
  roll_tick_ns_ = tick;
  input.state = {state.theta, state.p};
  // ROLL_MPC models forward motion. Preserve nonfinite inputs for model validation.
  input.speed = std::isfinite(state.u) && state.u < 0.0 ? 0.0 : state.u;
  input.yaw_rate = state.r;
  input.measured_steer = cached_eps_actual_angle_ * kDegToRad;
  input.previous_command = published_eps_rad_.value_or(input.measured_steer);
  input.steering_rate_ready = true;
  if (roll_heading_active_ && std::isfinite(state.phi))
    theta_reference += phi_pi_controller(state, dt);
  input.reference.fill({theta_reference, 0});
  input.tcn = {tick, roll_imu_ns_, true};
  const auto result = online_roll_model_->step(input);
  roll_command_valid_ = result.selected_valid;
  RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500,
      "ROLL_MPC %s solver=%s observer=%s tcn=%s",
      config_.roll_mpc_algorithm.c_str(), result.status, result.observer.status, result.tcn.status);
  if (!roll_command_valid_) online_roll_model_->reset();
  return roll_command_valid_ ? result.selected.front() : 0;
}

void BalanceController::control_timer_callback()
{
  if (pure_bench_) { pure_eps_bench_tick(); return; }
  auto callback_start_time = std::chrono::steady_clock::now();

  if (!has_active_vehicle_state_data())
  {
    return;
  }

  static uint64_t loop_count = 0;
  static auto last_freq_check = std::chrono::steady_clock::now();
  loop_count++;
  if (loop_count % 100 == 0)
  {
    auto now = std::chrono::steady_clock::now();
    auto duration =
        std::chrono::duration_cast<std::chrono::microseconds>(now - last_freq_check);
    double actual_freq = 100.0 / (duration.count() / 1e6);
    RCLCPP_INFO_THROTTLE(this->get_logger(), *get_clock(), 5000,
                         "Control Frequency Monitor - Target: 100Hz, Actual: "
                         "%.1fHz, Loop Count: %lu", actual_freq, loop_count);
    last_freq_check = now;
  }

  const double current_time = get_time_seconds();
  double dt = 0.01;
  if (!control_states_.first_run)
  {
    dt = current_time - last_time_;
    if (!std::isfinite(dt) || dt <= 0.0 || dt > 0.1)
    {
      dt = 0.01;
    }
  }
  if (uses_creep_wheel_odometry()) {
    update_wheel_imu_odometry(dt);
  }
  if (online_roll_model_) update_roll_speed(now().nanoseconds());
  if ((!online_roll_model_ || roll_rear_ns_) && config_.EXPERIMENT_SAFETY_ENABLED &&
      std::isfinite(robot_state_.u) &&
      std::abs(robot_state_.u) > config_.SAFETY_MAX_SPEED_MPS)
  {
    vehicle_is_falling_ = true;
    RCLCPP_ERROR_THROTTLE(this->get_logger(), *get_clock(), 1000,
                          "实验安全保护触发: 车速 %.2f m/s 超过阈值 %.2f m/s",
                          robot_state_.u, config_.SAFETY_MAX_SPEED_MPS);
  }

  double F_x = 0.0;
  double delta_cmd = 0.0;
  bool control_enabled = !vehicle_is_falling_;
  if (control_enabled)
  {
    control_states_.first_run = false;
    last_time_ = current_time;
    RobotState control_state = robot_state_;
    if (is_active_vehicle_state_source(VehicleStateSource::IMU)) {
      robot_state_.v = vy_observer_->value(now().nanoseconds());  // /robot_state.v, m/s
      control_state.v = 0.0;  // Keep the observation out of every IMU-mode control law.
    }
    auto control_output = my_combined_controller(control_state, dt);
    F_x = control_output.first;
    delta_cmd = control_output.second;

    if (online_roll_model_ && !roll_command_valid_) control_enabled = false;
    if (!std::isfinite(F_x) || !std::isfinite(delta_cmd))
    {
      vehicle_is_falling_ = true;
      RCLCPP_ERROR(this->get_logger(),
                   "控制器输出包含 NaN 或 Inf，已锁存停机保护");
      F_x = 0.0;
      delta_cmd = 0.0;
      control_enabled = false;
    }
  }
  else
  {
    last_time_ = current_time;
  }

  publish_motor_command(F_x, delta_cmd, current_time, control_enabled);

  // =============== 用时测量和统计 ===============
  auto callback_end_time = std::chrono::steady_clock::now();
  auto callback_duration = std::chrono::duration_cast<std::chrono::nanoseconds>(
      callback_end_time - callback_start_time);

  // 统计用时信息
  static std::vector<double> execution_times;
  static const size_t MAX_SAMPLES = 1000;  // 保留最近1000次的数据

  double execution_time_us = callback_duration.count() / 1000.0;  // 转换为微秒
  execution_times.push_back(execution_time_us);

  if (execution_times.size() > MAX_SAMPLES)
  {
    execution_times.erase(execution_times.begin());
  }

  // 每100次循环统计一次用时信息
  if (loop_count % 100 == 0 && execution_times.size() > 10)
  {
    double avg_time = 0.0;
    double max_time = 0.0;
    double min_time = std::numeric_limits<double>::max();

    for (double time : execution_times)
    {
      avg_time += time;
      max_time = std::max(max_time, time);
      min_time = std::min(min_time, time);
    }
    avg_time /= execution_times.size();

    // RCLCPP_INFO_THROTTLE(
    //     this->get_logger(), *get_clock(), 1000,
    //     "Control Timing - Avg: %.1f μs, Max: %.1f μs, Min: %.1f μs, "
    //     "Current: %.1f μs (Target: 10000.0 μs)",
    //     avg_time, max_time, min_time, execution_time_us);

    // 如果平均执行时间超过目标周期的80%，发出警告
    if (avg_time > 8000.0)
    {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *get_clock(), 10000,
                           "Control callback execution time (%.1f μs) is close to "
                           "the target period (10000.0 μs). Consider optimization.",
                           avg_time);
    }
  }
}

void BalanceController::publish_motor_command(
    double F_x, double delta_cmd, double current_time, bool control_enabled)
{
  auto motor_msg = can_msgs::msg::Motorcommands();
  const bool drive_front = config_.DRIVE_MOTOR_CONTROL_MODE == "front_only" ||
                           config_.DRIVE_MOTOR_CONTROL_MODE == "both";
  const bool drive_rear = config_.REAR_MOTOR_ENABLED &&
                          (config_.DRIVE_MOTOR_CONTROL_MODE == "rear_only" ||
                           config_.DRIVE_MOTOR_CONTROL_MODE == "both");
  const double wheel_torque_cmd = F_x * config_.WHEEL_RADIUS;

  motor_msg.rw_motor_enable = control_enabled && !pure_bench_ && drive_front;
  motor_msg.rw_motor_reverse = false;
  motor_msg.rw_motor_control_mode = MODE_TORQUE;
  motor_msg.rw_motor_target_rpm = 0;
  motor_msg.rw_motor_target_torque = motor_msg.rw_motor_enable ? wheel_torque_cmd : 0.0;
  motor_msg.rw_motor_heartbeat = motor203_heartbeat_counter_;
  motor203_heartbeat_counter_ = (motor203_heartbeat_counter_ + 1) % 16;

  motor_msg.rear_motor_enable = control_enabled && !pure_bench_ && drive_rear;
  motor_msg.rear_motor_reverse = false;
  motor_msg.rear_motor_control_mode = MODE_TORQUE;
  motor_msg.rear_motor_target_rpm = 0;
  if (motor_msg.rear_motor_enable)
  {
    double rear_torque = wheel_torque_cmd * config_.REAR_MOTOR_TORQUE_SCALE;
    if (rear_torque > 0.0)
    {
      rear_torque += config_.REAR_MOTOR_STATIC_FRICTION_TORQUE;
    }
    else if (rear_torque < 0.0)
    {
      rear_torque -= config_.REAR_MOTOR_STATIC_FRICTION_TORQUE;
    }
    motor_msg.rear_motor_target_torque = rear_torque;
  }
  motor_msg.rear_motor_heartbeat = rear_motor_heartbeat_counter_;
  rear_motor_heartbeat_counter_ = (rear_motor_heartbeat_counter_ + 1) % 16;

  motor_msg.eps_motor_enable = control_enabled;
  motor_msg.eps_motor_control_mode = MODE_ANGLE;
  motor_msg.eps_motor_target_torque = 0.0;
  if (control_enabled)
  {
    const double angle_deg = delta_cmd * kRadToDeg;
    const double delayed_angle_deg = apply_steering_command_delay(angle_deg, current_time);
    motor_msg.eps_motor_target_angle =
        apply_steering_command_first_order(delayed_angle_deg, current_time);
  }
  motor_msg.eps_motor_heartbeat = motor213_heartbeat_counter_;
  motor213_heartbeat_counter_ = (motor213_heartbeat_counter_ + 1) % 16;

  motor_commands_publisher_->publish(motor_msg);
  if (control_enabled) published_eps_rad_ = motor_msg.eps_motor_target_angle * kDegToRad;
  else published_eps_rad_.reset();
}

}  // namespace balance_assist_controller
