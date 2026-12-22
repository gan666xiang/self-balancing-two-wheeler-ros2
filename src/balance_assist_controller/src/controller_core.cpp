#include "balance_assist_controller/balance_controller.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

#include <unsupported/Eigen/MatrixFunctions>

using namespace Eigen;

namespace balance_assist_controller
{

namespace
{
constexpr double kRadToDeg = 180.0 / M_PI;
}

double BalanceController::compute_creep_theta_reference(const RobotState& state, double dt)
{
  const double theta_fixed = config_.CREEP_THETA_FIXED;
  const bool adaptive_requested = config_.CREEP_THETA_REFERENCE_MODE == "ADAPTIVE_PI";
  const bool imu_mode = is_active_vehicle_state_source(VehicleStateSource::IMU);
  const bool adaptive_enabled = adaptive_requested && imu_mode;
  const double safe_dt = (std::isfinite(dt) && dt > 0.0) ? dt : 0.01;

  // 保存自适应参考生成器的中间量，供诊断话题发布。
  double position_error = config_.CREEP_POSITION_REFERENCE - state.x;
  if (std::abs(position_error) < config_.POSITION_DEADBAND) {
    position_error = 0.0;
  }
  control_states_.creep_position_error = position_error;
  control_states_.creep_speed_reference = 0.0;
  control_states_.creep_speed_error = 0.0;
  control_states_.creep_theta_pi_offset = 0.0;

  // 进入IMU自适应模式时，以控制启动点为相对位置零点，并清空PI状态。
  if (adaptive_enabled && !control_states_.creep_adaptive_active) {
    reset_relative_odometry();
    control_states_.creep_pi_integral = 0.0;
    control_states_.creep_reference_initialized = false;
    control_states_.creep_adaptive_target_hold = false;
  }
  control_states_.creep_adaptive_active = adaptive_enabled;

  if (!control_states_.creep_reference_initialized) {
    control_states_.creep_theta_limited = theta_fixed;
    control_states_.creep_theta_command = theta_fixed;
    control_states_.creep_theta_command_dot = 0.0;
    control_states_.creep_theta_command_dot_dot = 0.0;
    control_states_.creep_theta_raw = theta_fixed;
    control_states_.creep_reference_initialized = true;
  }

  // RPM反馈超时时保持最近一次已经送入ADRC的目标角，不回退到固定角。
  if (adaptive_enabled && !odometry_.motor_data_valid) {
    if (!control_states_.creep_adaptive_target_hold) {
      held_creep_theta_command_ = control_states_.creep_theta_command;
      control_states_.creep_adaptive_target_hold = true;
    }
    control_states_.creep_theta_command = held_creep_theta_command_;
    control_states_.creep_theta_command_dot = 0.0;
    control_states_.creep_theta_command_dot_dot = 0.0;
    return control_states_.creep_theta_command;
  }

  control_states_.creep_adaptive_target_hold = false;

  double theta_raw = theta_fixed;
  if (adaptive_enabled) {
    const double u_ref = clamp(config_.CREEP_K_X * position_error,
                               -config_.CREEP_U_REF_MAX,
                               config_.CREEP_U_REF_MAX);
    double speed_error = u_ref - state.u;
    if (std::abs(speed_error) < config_.SPEED_DEADBAND) {
      speed_error = 0.0;
    }

    if (odometry_.stationary_detected) {
      control_states_.creep_pi_integral *= config_.PI_INTEGRAL_LEAK;
    } else if (odometry_.motor_data_valid) {
      control_states_.creep_pi_integral += speed_error * safe_dt;
      control_states_.creep_pi_integral = clamp(
          control_states_.creep_pi_integral,
          -config_.CREEP_PI_INTEGRAL_MAX,
          config_.CREEP_PI_INTEGRAL_MAX);
    }

    const double theta_pi = clamp(
        config_.CREEP_KP_THETA * speed_error +
            config_.CREEP_KI_THETA * control_states_.creep_pi_integral,
        -config_.CREEP_THETA_OFFSET_MAX,
        config_.CREEP_THETA_OFFSET_MAX);
    theta_raw = theta_fixed + theta_pi;
    control_states_.creep_speed_reference = u_ref;
    control_states_.creep_speed_error = speed_error;
    control_states_.creep_theta_pi_offset = theta_pi;
  } else {
    control_states_.creep_pi_integral = 0.0;
  }
  control_states_.creep_theta_raw = theta_raw;

  const double rate_limit = std::max(config_.CREEP_THETA_RATE_MAX, 0.0) * safe_dt;
  control_states_.creep_theta_limited = clamp(
      theta_raw,
      control_states_.creep_theta_limited - rate_limit,
      control_states_.creep_theta_limited + rate_limit);

  const double wn = std::max(config_.CREEP_TD_WN, 0.0);
  const double x1_dot = control_states_.creep_theta_command_dot;
  const double x2_dot = control_states_.creep_theta_command_dot_dot;
  const double x3_dot = -3.0 * wn * control_states_.creep_theta_command_dot_dot
                        - 3.0 * wn * wn * control_states_.creep_theta_command_dot
                        - wn * wn * wn *
                            (control_states_.creep_theta_command -
                             control_states_.creep_theta_limited);
  control_states_.creep_theta_command += x1_dot * safe_dt;
  control_states_.creep_theta_command_dot += x2_dot * safe_dt;
  control_states_.creep_theta_command_dot_dot += x3_dot * safe_dt;
  held_creep_theta_command_ = control_states_.creep_theta_command;
  return control_states_.creep_theta_command;
}

std::pair<double, double>
BalanceController::my_combined_controller(const RobotState& state, double dt)
{
  // 在总控制器中更新时间
  control_states_.sim_time += dt;
  if (imu_intent_state_received_)
  {
    publish_intent_input(imu_intent_state_, dt);
  }

  if (config_.TILT_FULL_CTRL_MODE != "MPC_ROLL_DECOUPLED") {
    decoupled_roll_mpc_.reset();
  }
  double F_xr = 0.0;
  const bool online = config_.TILT_FULL_CTRL_MODE == "ROLL_MPC";
  double theta_cmd = config_.TARGET_THETA;
  const double online_delta = online ? online_roll_step(state, dt, theta_cmd) : 0.0;
  double F_xf_PID = (!online || roll_command_valid_) ? speed_controller(state, F_xr, dt) : 0.0;
  double F_xf = 0.0;
  double delta_cmd = 0.0;
  double theta_cmd_creep = config_.CREEP_THETA_FIXED;

  const bool mode_change_requested =
      config_.TILT_FULL_CTRL_MODE == "MODE_CHANGE" ||
      config_.TILT_FULL_CTRL_MODE == "mode_change";

  if (!mode_change_requested)
  {
    control_states_.mode_change_active = false;
    control_states_.mode_change_switched_to_straight = false;
    control_states_.mode_change_start_time = control_states_.sim_time;
  }

  const bool adrc_creep_requested =
      config_.TILT_FULL_CTRL_MODE == "TILT_S_ADRC_CREEP";
  if (!adrc_creep_requested) {
    control_states_.creep_adaptive_active = false;
    control_states_.creep_adaptive_target_hold = false;
    control_states_.creep_reference_initialized = false;
  }

  // RCLCPP_INFO_THROTTLE(
  //   this->get_logger(), *get_clock(), 500,
  //   "theta_cmd = %.3f ",
  //   config_.TARGET_THETA);

  if (online) {
    F_xf = F_xf_PID;
    delta_cmd = online_delta;
  }
  else if (config_.TILT_FULL_CTRL_MODE == "MPC_ROLL_DECOUPLED")
  {
    // Same longitudinal ownership as TILT_S_ADRC: no MPC force correction.
    F_xf = F_xf_PID;
    delta_cmd = decoupled_roll_mpc_discrete(state, dt);
  }
  else if (config_.TILT_FULL_CTRL_MODE == "MPC_THETA_INTEGRAL")
  {
    auto [F_xf_lqr, delta_cmd_lqr] = theta_integral_mpc_discrete(state, F_xf_PID, dt);
    F_xf = F_xf_lqr;
    delta_cmd = delta_cmd_lqr;
    // RCLCPP_DEBUG(this->get_logger(), "MPC_OUT_F_xf: %.2f, MPC_OUT_delta_cmd: %.2f°", F_xf, delta_cmd * 180.0 / M_PI);
  }
  else if (config_.TILT_FULL_CTRL_MODE == "MPC_THETA_INTEGRAL_ESO")
  {
    theta_cmd = config_.TARGET_THETA + phi_pi_controller(state, dt);
    auto [F_xf_mpc_eso, delta_cmd_mpc_eso] = theta_integral_mpc_eso_discrete(state, theta_cmd, F_xf_PID, dt);
    F_xf = F_xf_mpc_eso;
    delta_cmd = delta_cmd_mpc_eso;
    RCLCPP_DEBUG(this->get_logger(), "MPC-ESO_OUT_F_xf: %.2f, MPC-ESO_OUT_delta_cmd: %.2f°", F_xf, delta_cmd * 180.0 / M_PI);
  }
  else if (config_.TILT_FULL_CTRL_MODE == "SINGLE_INPUT_F_LQR_CREEP")
  {
    auto [F_xf_new, delta_cmd_new] = single_input_f_lqr_creep_controller(state, dt);
    F_xf = F_xf_new;
    delta_cmd = delta_cmd_new;
    RCLCPP_INFO(this->get_logger(), "使用SINGLE_INPUT_F_LQR_CREEP模式");
  }
  else if (config_.TILT_FULL_CTRL_MODE == "LQR_THETA_INTEGRAL")
  {
    auto [F_xf_lqr, delta_cmd_lqr] = theta_integral_lqr_discrete(state, F_xf_PID, dt);
    F_xf = F_xf_lqr;
    delta_cmd = delta_cmd_lqr;
  }
  else if (config_.TILT_FULL_CTRL_MODE == "LQR_THETA_PHI_LIGHT")
  {
    auto [F_xf_lqr, delta_cmd_lqr] = theta_phi_lqr_light_discrete(state, F_xf_PID, dt);
    F_xf = F_xf_lqr;
    delta_cmd = delta_cmd_lqr;
  }

  else if (config_.TILT_FULL_CTRL_MODE == "TILT_S_ADRC")
  {
    theta_cmd = config_.TARGET_THETA + phi_pi_controller(state, dt);
    double theta_now = state.theta;  // 当前侧倾角
    delta_cmd = BalanceController::second_order_adrc(theta_cmd, theta_now, dt);
    F_xf = F_xf_PID;;
    // RCLCPP_INFO(this->get_logger(), "v_state: %.2f, delta_cmd: %.2f°", state.u, delta_cmd * 180.0 / M_PI);
    // RCLCPP_INFO(this->get_logger(), "使用二阶ADRC模式");
  }
  else if (config_.TILT_FULL_CTRL_MODE == "TILT_S_ADRC_CREEP")
  {
    double theta_now = state.theta;
    theta_cmd_creep = compute_creep_theta_reference(state, dt);
    double F_xf_new = BalanceController::second_order_adrc_creep(
        theta_cmd_creep, theta_now, dt,
        control_states_.creep_theta_command_dot,
        control_states_.creep_theta_command_dot_dot);
    F_xf = F_xf_new;
    theta_cmd = theta_cmd_creep;
    delta_cmd = 38.0 * M_PI / 180.0;
  }

  else if (mode_change_requested)
  {
    constexpr double kModeChangeCreepDuration = 20.0;    //原地持续时间
    double theta_now = state.theta;

    if (!control_states_.mode_change_active)
    {
      control_states_.mode_change_active = true;
      control_states_.mode_change_switched_to_straight = false;
      control_states_.mode_change_start_time = control_states_.sim_time;
      RCLCPP_INFO(this->get_logger(),
                  "MODE_CHANGE启动：先运行TILT_S_ADRC_CREEP原地平衡%.1fs",
                  kModeChangeCreepDuration);
    }

    const double elapsed =
        control_states_.sim_time - control_states_.mode_change_start_time;
    if (elapsed < kModeChangeCreepDuration)
    {
      F_xf = BalanceController::second_order_adrc_creep(
          theta_cmd_creep, theta_now, dt);
      theta_cmd = theta_cmd_creep;
      delta_cmd = 38.0 * M_PI / 180.0;
      RCLCPP_INFO_THROTTLE(this->get_logger(), *get_clock(), 1000,
                           "MODE_CHANGE: 原地平衡阶段 %.2f / %.2f s",
                           elapsed, kModeChangeCreepDuration);
    }
    else
    {
      if (!control_states_.mode_change_switched_to_straight)
      {
        control_states_.mode_change_switched_to_straight = true;
        control_states_.second_order_z1 = theta_now;
        control_states_.second_order_z2 = 0.0;
        control_states_.second_order_z3 = 0.0;
        control_states_.second_order_last_delta = 0.0;
        RCLCPP_INFO(this->get_logger(),
                    "MODE_CHANGE: 已切换到TILT_S_ADRC直线平衡阶段");
      }

      theta_cmd = config_.TARGET_THETA + phi_pi_controller(state, dt);
      delta_cmd = BalanceController::second_order_adrc(theta_cmd, theta_now, dt);
      F_xf = F_xf_PID;
      RCLCPP_INFO_THROTTLE(this->get_logger(), *get_clock(), 1000,
                           "MODE_CHANGE: 直线平衡阶段，已运行 %.2f s",
                           elapsed - kModeChangeCreepDuration);
    }
  }

  else if (config_.TILT_FULL_CTRL_MODE == "TSET_MODE")
  {
        // ========== ADRC 控制器跟踪一阶系统阶跃信号测试 ==========
    static double y_prev = 0.0;        // 系统输出
    static double z1 = 0.0;            // ESO: 估计输出
    static double z2 = 0.0;            // ESO: 估计总扰动
    static double u_prev = 0.0;        // 上一时刻控制输入
    static int print_counter = 0;
    static double integral_error = 0.0;


    RCLCPP_INFO(this->get_logger(),
                    "ADRC PREV DATA - dt: %.3f, y: %.3f, u: %.3f, z1: %.3f, z2: %.3f",
                    dt, y_prev, u_prev, z1, z2);


    RCLCPP_INFO(this->get_logger(), "TEST_MODE: ADRC一阶阶跃跟踪");

    // 配置参数
    double step_time = config_.test_mode_step_time;
    double step_amplitude = config_.test_mode_step_amplitude;
    double tau = config_.test_mode_tau;
    double B0 = config_.test_mode_ADRC_B0 / tau;
    double wo = config_.test_mode_ADRC_WO;
    double wc = config_.test_mode_ADRC_WC;
    double ki = wc * 0.1;



    // 阶跃参考信号
    double ref_signal = (control_states_.sim_time >= step_time) ? step_amplitude : 0.0;

    // --- 2阶ESO ---
    double e = y_prev - z1;
    double l1 = 2.0 * wo;
    double l2 = wo * wo;
    z1 += (z2 + B0 * u_prev + l1 * e) * dt;
    z2 += (l2 * e) * dt;  // 使用上一时刻u，与tilt_s_adrc一致

    // --- P控制律 ---
    //double u0 = wc * (ref_signal - z1) + ki * integral_error;
    double u0 = wc * (ref_signal - y_prev);
    double u = (u0 - z2) / B0;
    //u = std::max(-10.0, std::min(10.0, u));  // 限幅

    // --- 一阶系统：dy/dt = (-y + B0*u)/tau ---
    double y_dot = (-y_prev + B0 * u) / tau;
    double y_current = y_prev + y_dot * dt;
    //y_current = std::max(-5.0, std::min(5.0, y_current));

    RCLCPP_INFO(this->get_logger(), "TEST_MODE: - step_time: %.3f, step_amplitude: %.3f, tau: %.3f, B0: %.3f, wo: %.3f, wc: %.3f, l1: %.3f, l2: %.3f, e: %.3f, u0: %.3f, u: %.3f, z1: %.3f, z2: %.3f" ,
                step_time, step_amplitude, tau, B0, wo, wc, l1, l2, e, u0, u, z1, z2);

    // 更新状态
    y_prev = y_current;
    u_prev = u;

    // 积分绝对误差
    integral_error += (ref_signal - y_current) * dt;

    // 发布数据
    auto adrc_msg = can_msgs::msg::AdrcTest();
    adrc_msg.stamp = this->get_clock()->now();
    adrc_msg.ref_signal = ref_signal;
    adrc_msg.output_signal = y_current;
    adrc_msg.error = ref_signal - y_current;
    adrc_msg.control_input = u;
    adrc_msg.eso_z1 = z1;
    adrc_msg.eso_z2 = z2;
    adrc_msg.time = control_states_.sim_time;
    adrc_msg.integral_error = integral_error;
    adrc_msg.tracking_error = std::abs(ref_signal - y_current);
    adrc_test_publisher_->publish(adrc_msg);

    // 打印

    RCLCPP_INFO(this->get_logger(),
                    "ADRC test - t: %.3f, ref: %.3f, y: %.3f, err: %.3f, u: %.3f, z1: %.3f, z2: %.3f",
                    control_states_.sim_time, ref_signal, y_current,
                    ref_signal - y_current, u, z1, z2);

    print_counter++;

    // 清除其他输出（测试模式专用）
    F_xf = 0.0;
    delta_cmd = 0.0;

    if (print_counter % 100 == 0) {
        RCLCPP_INFO(this->get_logger(), "TEST_MODE: ADRC一阶阶跃跟踪");
    }

  }


  else
  {
    // 否则设置为LQR_THETA_INTEGRAL模式
    config_.TILT_FULL_CTRL_MODE = "LQR_THETA_INTEGRAL";
    auto [F_xf_lqr, delta_cmd_lqr] = theta_integral_lqr_discrete(state, F_xf_PID, dt);
    F_xf = F_xf_lqr;
    delta_cmd = delta_cmd_lqr;
  }

  // =============== 发布机器人状态消息 ===============
  auto robot_state_msg = can_msgs::msg::RobotState();
  robot_state_msg.stamp = this->get_clock()->now();
  robot_state_msg.u = robot_state_.u;
  robot_state_msg.v = robot_state_.v;
  robot_state_msg.r = robot_state_.r;
  robot_state_msg.phi = robot_state_.phi;
  robot_state_msg.theta = robot_state_.theta;
  robot_state_msg.p = robot_state_.p;
  robot_state_msg.x = robot_state_.x;
  robot_state_msg.y = robot_state_.y;
  robot_state_msg.delta = robot_state_.delta;
  robot_state_msg.p_delta = robot_state_.p_delta;
  robot_state_msg.f_xf = robot_state_.F_xf;
  robot_state_msg.theta_cmd = theta_cmd;

  robot_state_publisher_->publish(robot_state_msg);

  const double F_x = F_xf;
  return std::make_pair(F_x, delta_cmd);
}

// =============== 侧倾控制器 ===============
std::pair<double, double> BalanceController::tilt_controller(const RobotState& state,
                                                             double dt)
{
  double theta_now = state.theta;
  double delta_now = state.delta;
  RCLCPP_INFO(this->get_logger(), "当前侧倾角: %.2f°, 当前转向角: %.2f°, dt: %.4f",
              theta_now * 180.0 / M_PI, delta_now * 180.0 / M_PI, dt);
  double phi_now = state.phi;
  double r_now = state.r;
  double theta_cmd = 0.0;  // 目标侧倾角

  double error = theta_cmd - theta_now;

  double F_xf = 0.0;       // 初始化 F_xf
  double delta_cmd = 0.0;  // 初始化 delta_cmd

  // This alternate tilt-only entry does not run the longitudinal controller.
  if (config_.TILT_FULL_CTRL_MODE == "MPC_ROLL_DECOUPLED")
  {
    return {0.0, decoupled_roll_mpc_discrete(state, dt)};
  }
  decoupled_roll_mpc_.reset();
  // 如果启用 MPC 同时控制 F_xf 和 delta
  if (config_.TILT_FULL_CTRL_MODE == "MPC_THETA_INTEGRAL")
  {
    auto [F_xf_new, delta_cmd_new] = theta_integral_mpc_discrete(state, 0.0, dt);
    F_xf = F_xf_new;
    delta_cmd = delta_cmd_new;
    RCLCPP_INFO(this->get_logger(), "使用MPC_THETA_INTEGRAL模式");
  }

  else if (config_.TILT_FULL_CTRL_MODE == "SINGLE_INPUT_F_LQR_CREEP")
  {
    auto [F_xf_new, delta_cmd_new] = single_input_f_lqr_creep_controller(state, dt);
    F_xf = F_xf_new;
    delta_cmd = delta_cmd_new;
    RCLCPP_INFO(this->get_logger(), "使用SINGLE_INPUT_F_LQR_CREEP模式");
  }
  else if (config_.TILT_FULL_CTRL_MODE == "MPC_SINGLE_INPUT")
  {
    auto [F_xf_mpc, delta_cmd_mpc] = single_input_f_lqr_creep_controller_MPC(state, dt);
    F_xf = F_xf_mpc;
    F_xf = 0.0;
    delta_cmd = delta_cmd_mpc;
  }



  RCLCPP_INFO(this->get_logger(), "目标转向角: %.2f°", delta_cmd * 180.0 / M_PI);

  return std::make_pair(F_xf, delta_cmd);
}

// =============== 车速控制器 ===============
double BalanceController::speed_controller(const RobotState& state, double F_xr,
  double dt)
{
// 对速度测量进行低通滤波，减少传感器噪声影响
const double speed_filter_alpha = 0.3;  // 滤波系数，越小越平滑
speed_measurement_filtered_ =
    speed_filter_alpha * state.u +
    (1.0 - speed_filter_alpha) * speed_measurement_filtered_;

double u_now = speed_measurement_filtered_;
double delta_now = state.delta;

// 获取当前时间并计算动态目标速度
double current_time = get_time_seconds();
double dynamic_target_speed = get_dynamic_target_speed(current_time);

// 计算速度误差，添加死区避免过度控制
double error = dynamic_target_speed - u_now;
const double speed_deadband = 0.05;  // 50mm/s 死区
if (std::abs(error) < speed_deadband)
{
error = 0.0;
}

// 微分项计算，使用更强的滤波
double de = 0.0;
if (control_states_.speed_prev_e != 0.0)
{
de = (error - control_states_.speed_prev_e) / dt;
}
// 增强微分滤波，减少高频噪声
control_states_.speed_d_filt =
config_.ALPHA_D * de + (1.0 - config_.ALPHA_D) * control_states_.speed_d_filt;

// PID控制量计算
double ctl =
(config_.SPEED_KP * error + config_.SPEED_KI * control_states_.speed_int +
config_.SPEED_KD * control_states_.speed_d_filt);

double F_max = config_.MAX_TORQUE / config_.WHEEL_RADIUS;

// 改进的抗饱和积分
if (std::abs(ctl) < F_max * 0.9)  // 在90%饱和前允许积分
{
control_states_.speed_int += error * dt;
// 限制积分项范围，防止积分饱和
const double int_max = F_max * 0.5;
control_states_.speed_int = BalanceController::clamp(control_states_.speed_int, -int_max, int_max);
}

// 添加速率限制，防止控制量突变
const double max_rate = F_max * 2.0 * dt;  // 限制变化率
double ctl_limited = BalanceController::clamp(
    ctl, speed_control_previous_ - max_rate,
    speed_control_previous_ + max_rate);
speed_control_previous_ = ctl_limited;

control_states_.speed_prev_e = error;

return BalanceController::clamp(ctl_limited, -F_max, F_max);
}

double BalanceController::second_order_adrc(double theta_cmd, double theta_now, double dt)
  {
    RCLCPP_INFO_THROTTLE(
    this->get_logger(), *get_clock(), 1000,
    "ADRC: WO = %.1f, B0 = %.1f, WC = %.1f, ",
    config_.second_order_ADRC_WO,
    config_.second_order_ADRC_B0,
    config_.second_order_ADRC_WC);

    // === 3 阶 ESO（角速度观测 + 扰动估计） ===
    double e = theta_now - control_states_.second_order_z1;
    double wo = config_.second_order_ADRC_WO;
    double B0 = config_.second_order_ADRC_B0; //-24

    double l1 = 3 * wo;
    double l2 = 3 * wo * wo;
    double l3 = wo * wo * wo;

    double z1_dot = control_states_.second_order_z2 + l1 * e;
    double z2_dot = control_states_.second_order_z3 + B0 * control_states_.second_order_last_delta + l2 * e;
    double z3_dot = l3 * e;

    control_states_.second_order_z1 += z1_dot * dt;
    control_states_.second_order_z2 += z2_dot * dt;
    control_states_.second_order_z3 += z3_dot * dt;

    // PD 控制律
    double wc = config_.second_order_ADRC_WC;
    double kp = wc * wc;
    double kd = wc * 2;

    // double u0 = kp * (theta_cmd - control_states_.second_order_z1)
    //             - kd * control_states_.second_order_z2;

    double u0 = kp * (theta_cmd - theta_now)
                 - kd * control_states_.second_order_z2;
    double delta_cmd = (u0 - control_states_.second_order_z3) / B0;
    // 限幅
    delta_cmd = BalanceController::clamp(delta_cmd, -config_.MAX_STEER, config_.MAX_STEER);

    // 记录给下一次 ESO 使用
    control_states_.second_order_last_delta = delta_cmd;

    // 发布二阶ADRC ESO观测结果
    auto eso_msg = can_msgs::msg::AdrcTest();
    eso_msg.stamp = this->get_clock()->now();
    eso_msg.ref_signal = theta_cmd * 180.0 / M_PI;  // 转换为角度
    eso_msg.output_signal = theta_now * 180.0 / M_PI;  // 转换为角度
    eso_msg.eso_z1 = control_states_.second_order_z1;
    eso_msg.eso_z2 = control_states_.second_order_z2;
    eso_msg.eso_z3 = control_states_.second_order_z3;
    eso_msg.time = control_states_.sim_time;
    eso_msg.control_input = delta_cmd;
    eso_msg.error = (theta_cmd - theta_now) * 180.0 / M_PI;  // 转换为角度
    second_order_eso_publisher_->publish(eso_msg);

    // std::cout<< "z1:" << control_states_.second_order_z1 << std::endl;
    // std::cout<< "z2:" << control_states_.second_order_z2 << std::endl;
    // std::cout<< "z3:" << control_states_.second_order_z3 << std::endl;
    // std::cout<< "u0:" << u0 << std::endl;
    // std::cout<< "theta_cmd:" << theta_cmd * 180.0/M_PI << std::endl;
    // std::cout<< "theta_now:" << theta_now * 180.0/M_PI << std::endl;

    return delta_cmd;
  }
  double BalanceController::second_order_adrc_creep(
      double theta_cmd, double theta_now, double dt,
      double theta_cmd_dot, double theta_cmd_dot_dot)
{
    // === 3 阶 ESO（角速度观测 + 扰动估计） ===

    theta_cmd = theta_cmd / M_PI * 180.0;
    theta_now = theta_now / M_PI * 180.0;

	    double e = theta_now - control_states_.second_order_z1_creep;
	    double wo = config_.second_order_ADRC_WO_creep;
	    const double B0_default =
	        (std::abs(config_.second_order_ADRC_B0_creep) > 1e-9)
	            ? config_.second_order_ADRC_B0_creep
	            : -1e-9;
	    double B0_eso = B0_default;
	    if (control_states_.second_order_last_delta_creep > 0.0) {
	        B0_eso = config_.second_order_ADRC_B0_creep_f;
	    } else if (control_states_.second_order_last_delta_creep < 0.0) {
	        B0_eso = config_.second_order_ADRC_B0_creep_r;
	    }
	    if (std::abs(B0_eso) <= 1e-9) {
	        B0_eso = B0_default;
	    }

    double l1 = 3 * wo;
    double l2 = 3 * wo * wo;
    double l3 = wo * wo * wo;

    double z1_dot = control_states_.second_order_z2_creep + l1 * e;
	    double z2_dot = control_states_.second_order_z3_creep + B0_eso * control_states_.second_order_last_delta_creep + l2 * e;
    double z3_dot = l3 * e;

    control_states_.second_order_z1_creep += z1_dot * dt;
    control_states_.second_order_z2_creep += z2_dot * dt;
    control_states_.second_order_z3_creep += z3_dot * dt;

    // PD 控制律
    double wc = config_.second_order_ADRC_WC_creep;
    double kp = wc * wc;
    double kd = wc * 2;

    // double u0 = kp * (theta_cmd - control_states_.second_order_z1)
    //             - kd * control_states_.second_order_z2;

    double u0 = kp * (theta_cmd - theta_now)
                - kd * control_states_.second_order_z2_creep;

    // 参考角导数作为前馈项；当前模型的主要输入仍为前轮力，
    // 导数为零时保持原有PD行为。
    u0 += theta_cmd_dot_dot * kRadToDeg + kd * theta_cmd_dot * kRadToDeg;

    // double u0 = kp * (theta_cmd - theta_now)
    //              - kd * control_states_.second_order_z2_creep;
	    const double adrc_numerator = u0 - control_states_.second_order_z3_creep;
	    const double F_xf_estimate = adrc_numerator / B0_default;
	    double B0_control =
	        (F_xf_estimate >= 0.0) ? config_.second_order_ADRC_B0_creep_f
	                               : config_.second_order_ADRC_B0_creep_r;
	    if (std::abs(B0_control) <= 1e-9) {
	        B0_control = B0_default;
	    }
	    double F_xf = adrc_numerator / B0_control;
                                                                                                                                                    // 限幅
    F_xf = BalanceController::clamp(F_xf, -config_.MAX_TORQUE / config_.WHEEL_RADIUS, config_.MAX_TORQUE / config_.WHEEL_RADIUS);

    // 记录给下一次 ESO 使用
    control_states_.second_order_last_delta_creep = F_xf;

    // 发布ESO爬行状态数据
    auto eso_msg = can_msgs::msg::AdrcTest();
    eso_msg.stamp = this->get_clock()->now();
    eso_msg.ref_signal = theta_cmd;
    eso_msg.output_signal = theta_now;
    eso_msg.eso_z1 = control_states_.second_order_z1_creep;
    eso_msg.eso_z2 = control_states_.second_order_z2_creep;
    eso_msg.eso_z3 = control_states_.second_order_z3_creep;
    eso_msg.time = control_states_.sim_time;
    eso_msg.control_input = F_xf;
    eso_msg.error = theta_cmd - theta_now;
    eso_creep_publisher_->publish(eso_msg);

    double control_output = F_xf;
    const double filter_alpha = 0.3;
    control_states_.second_order_adrc_output_filtered =
        filter_alpha * control_output +
        (1.0 - filter_alpha) * control_states_.second_order_adrc_output_filtered;
    control_output = control_states_.second_order_adrc_output_filtered;

    // 结构化发布自适应 ADRC 数据，PlotJuggler 可直接展开每个字段。
    auto adaptive_msg = can_msgs::msg::AdaptiveAdrcData();
    adaptive_msg.stamp = this->get_clock()->now();
    adaptive_msg.time = control_states_.sim_time;
    adaptive_msg.adaptive_enabled = control_states_.creep_adaptive_active;
    adaptive_msg.target_hold = control_states_.creep_adaptive_target_hold;
    adaptive_msg.theta_fixed = config_.CREEP_THETA_FIXED;
    adaptive_msg.theta_raw = control_states_.creep_theta_raw;
    adaptive_msg.theta_limited = control_states_.creep_theta_limited;
    adaptive_msg.theta_command = control_states_.creep_theta_command;
    adaptive_msg.theta_command_dot = control_states_.creep_theta_command_dot;
    adaptive_msg.theta_command_dot_dot = control_states_.creep_theta_command_dot_dot;
    adaptive_msg.position = robot_state_.x;
    adaptive_msg.position_reference = config_.CREEP_POSITION_REFERENCE;
    adaptive_msg.position_error = control_states_.creep_position_error;
    adaptive_msg.speed_reference = control_states_.creep_speed_reference;
    adaptive_msg.speed_measurement = robot_state_.u;
    adaptive_msg.speed_error = control_states_.creep_speed_error;
    adaptive_msg.pi_integral = control_states_.creep_pi_integral;
    adaptive_msg.theta_pi_offset = control_states_.creep_theta_pi_offset;
    adaptive_msg.theta_measurement = theta_now * M_PI / 180.0;
    adaptive_msg.theta_error = (theta_cmd - theta_now) * M_PI / 180.0;
    adaptive_msg.eso_z1 = control_states_.second_order_z1_creep * M_PI / 180.0;
    adaptive_msg.eso_z2 = control_states_.second_order_z2_creep * M_PI / 180.0;
    adaptive_msg.eso_z3 = control_states_.second_order_z3_creep * M_PI / 180.0;
    adaptive_msg.control_input = F_xf;
    adaptive_msg.filtered_control_output = control_output;
    adaptive_msg.tracking_error = std::abs(adaptive_msg.theta_error);
    adaptive_adrc_publisher_->publish(adaptive_msg);

    //return F_xf;
    return control_output;
  }


// =============== 初始化 / 复位 ===============
void BalanceController::reset_all_states()
{
  decoupled_roll_mpc_.reset();
  control_states_ = ControlStates{};
  odometry_ = WheelImuOdometry{};
  precise_rear_rpm_received_ = false;
  last_rear_rpm_time_sec_ = -1.0;
  held_creep_theta_command_ = 0.0;
  steering_command_delay_buffer_.clear();
  speed_measurement_filtered_ = 0.0;
  speed_control_previous_ = 0.0;
  steering_command_first_order_initialized_ = false;
  steering_command_first_order_output_deg_ = 0.0;
  steering_command_first_order_last_time_sec_ = 0.0;
}

void BalanceController::init_controllers()
{
  reset_all_states();
  // 初始化时重置时间
  control_states_.sim_time = 0.0;
  RCLCPP_INFO(this->get_logger(), "控制器初始化完成");
}

// =============== 工具函数 ===============
double BalanceController::get_time_seconds()
{
  auto now = std::chrono::steady_clock::now();
  auto duration =
      std::chrono::duration_cast<std::chrono::microseconds>(now - start_time_);
  return duration.count() / 1e6;
}

double BalanceController::get_dynamic_target_speed(double current_time)
{
  // 计算动态目标速度
  // - 变化开始前：保持初始目标速度
  // - 变化过程中：线性降低到最终目标速度
  // - 变化结束后：保持最终目标速度

  double start_time = config_.SPEED_CHANGE_START_TIME;
  double end_time = start_time + config_.SPEED_CHANGE_DURATION;
  double initial_speed = config_.INITIAL_TARGET_SPEED;
  double final_speed = config_.FINAL_TARGET_SPEED;

  if (current_time <= start_time)
  {
    // 变化开始前，保持初始速度
    return initial_speed;
  }
  else if (current_time >= end_time)
  {
    // 变化结束后，保持最终速度
    return final_speed;
  }
  else
  {
    // 变化过程中，线性插值
    double progress = (current_time - start_time) / config_.SPEED_CHANGE_DURATION;
    double target_speed = initial_speed + (final_speed - initial_speed) * progress;

    return target_speed;
  }
}

double BalanceController::normalize_angle(double angle)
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

double BalanceController::apply_steering_command_delay(
    double command_angle_deg, double current_time_sec)
{
  if (!config_.STEERING_COMMAND_DELAY_ENABLED ||
      config_.STEERING_COMMAND_DELAY_SEC <= 0.0)
  {
    steering_command_delay_buffer_.clear();
    return command_angle_deg;
  }

  steering_command_delay_buffer_.emplace_back(current_time_sec, command_angle_deg);

  const double target_time = current_time_sec - config_.STEERING_COMMAND_DELAY_SEC;
  double delayed_angle_deg = steering_command_delay_buffer_.front().second;
  while (!steering_command_delay_buffer_.empty() &&
         steering_command_delay_buffer_.front().first <= target_time)
  {
    delayed_angle_deg = steering_command_delay_buffer_.front().second;
    steering_command_delay_buffer_.pop_front();
  }

  while (steering_command_delay_buffer_.size() > 1000)
  {
    steering_command_delay_buffer_.pop_front();
  }

  return delayed_angle_deg;
}

double BalanceController::apply_steering_command_first_order(
    double command_angle_deg, double current_time_sec)
{
  if (!config_.STEERING_COMMAND_FIRST_ORDER_ENABLED ||
      config_.STEERING_COMMAND_FIRST_ORDER_TAU_SEC <= 0.0)
  {
    steering_command_first_order_initialized_ = false;
    steering_command_first_order_output_deg_ = command_angle_deg;
    steering_command_first_order_last_time_sec_ = current_time_sec;
    return command_angle_deg;
  }

  if (!steering_command_first_order_initialized_)
  {
    steering_command_first_order_initialized_ = true;
    steering_command_first_order_output_deg_ = command_angle_deg;
    steering_command_first_order_last_time_sec_ = current_time_sec;
    return command_angle_deg;
  }

  double dt = current_time_sec - steering_command_first_order_last_time_sec_;
  if (dt <= 0.0)
  {
    dt = 0.01;
  }
  steering_command_first_order_last_time_sec_ = current_time_sec;

  const double alpha = 1.0 - std::exp(-dt / config_.STEERING_COMMAND_FIRST_ORDER_TAU_SEC);
  steering_command_first_order_output_deg_ +=
      alpha * (command_angle_deg - steering_command_first_order_output_deg_);

  return steering_command_first_order_output_deg_;
}

}  // namespace balance_assist_controller
