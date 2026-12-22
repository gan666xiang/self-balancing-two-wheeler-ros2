#ifndef BALANCE_ASSIST_CONTROLLER__BALANCE_CONTROLLER_HPP_
#define BALANCE_ASSIST_CONTROLLER__BALANCE_CONTROLLER_HPP_

#include <rclcpp/rclcpp.hpp>
#include "balance_assist_controller/decoupled_roll_mpc.hpp"

#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/empty.hpp>
#include <can_msgs/msg/imudata.hpp>
#include <can_msgs/msg/epsvcu.hpp>
#include <can_msgs/msg/mcuvcu.hpp>
#include "can_msgs/msg/motorcommands.hpp"
#include "can_msgs/msg/robot_state.hpp"
#include "can_msgs/msg/adrc_test.hpp"
#include "can_msgs/msg/adaptive_adrc_data.hpp"
#include <can_msgs/msg/insdata.hpp>
#include "can_msgs/msg/mpc_eso_estimate.hpp"
#include "can_msgs/msg/mpc_eso_prediction.hpp"
#include "can_msgs/msg/intent_input.hpp"

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <Eigen/Dense>
#include <memory>
#include <chrono>
#include <functional>
#include <algorithm>
#include <cstring>
#include <array>
#include <optional>
#include <vector>
#include <deque>
#include <map>
#include <utility>
#include <unsupported/Eigen/MatrixFunctions>
//参数文件
#include <std_srvs/srv/trigger.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>

namespace eso_tcn_roll { class Model; }

namespace balance_assist_controller
{

class VehicleVyObserver;
struct PureEpsBench;

// 车辆参数结构体
struct VehicleParams
{
  double L_F = 0.6985;           // 前轮距
  double L_R = 0.664;            // 后轮距
  double WHEEL_BASE = 1.146;    // 轴距
  double WHEEL_RADIUS = 0.2335;  // 轮半径
};


// 控制状态结构体
struct ControlStates
{
  // 仿真时间
  double sim_time = 0.0;

  // 速度控制 PID
  double speed_int = 0.0;
  double speed_prev_e = 0.0;
  double speed_d_filt = 0.0;

  // IMU模式下的蠕动自适应目标角状态
  double creep_pi_integral = 0.0;
  double creep_theta_raw = 0.0;
  double creep_theta_command = 0.0;
  double creep_theta_command_dot = 0.0;
  double creep_theta_command_dot_dot = 0.0;
  double creep_theta_limited = 0.0;
  double creep_position_error = 0.0;
  double creep_speed_reference = 0.0;
  double creep_speed_error = 0.0;
  double creep_theta_pi_offset = 0.0;
  bool creep_reference_initialized = false;
  bool creep_adaptive_active = false;
  bool creep_adaptive_target_hold = false;

  // 侧倾角转向环 ADRC (3rd order ESO) 
  double second_order_z1 = 0.0;          // 估计侧倾角 (全阶ESO)
  double second_order_z2 = 0.0;          // 估计侧倾角速度 (全阶ESO)
  double second_order_z3 = 0.0;          // 估计扰动 (全阶ESO)
  double second_order_last_delta = 0.0;  // 上次 δ_cmd
  double second_order_integral = 0.0;    // 误差积分状态，暂时不使用

  double second_order_z1_creep = 0.0;          // 估计侧倾角 (全阶ESO)
  double second_order_z2_creep = 0.0;          // 估计侧倾角速度 (全阶ESO)
  double second_order_z3_creep = 0.0;          // 估计扰动 (全阶ESO)
  double second_order_last_delta_creep = 0.0;  // 上次 δ_cmd
  double second_order_integral_creep = 0.0;    // 误差积分状态，暂时不使用
  double second_order_adrc_output_filtered = 0.0;

  // MODE_CHANGE: 先原地平衡，再切换到直线平衡
  bool mode_change_active = false;
  bool mode_change_switched_to_straight = false;
  double mode_change_start_time = 0.0;
  
  // TUDO: NEW ── 侧倾角转向环 ADRC (二阶 ESO) ──
  double tilt_s_z1 = 0.0;          // 估计 δ
  double tilt_s_z2 = 0.0;          // 估计 δ̇
  double tilt_s_last_delta = 0.0;  // 上次 δ_cmd
  
  // θ积分扩展状态LQR控制状态
  Eigen::Matrix<double, 2, 4> lqr_theta_integral_K;  // θ积分扩展状态LQR增益 (4x2矩阵)
  bool lqr_theta_integral_initialized = false;
  double theta_integral = 0.0;  // θ积分状态

  // θ-φ轻量状态LQR控制状态
  Eigen::Matrix<double, 1, 4> lqr_theta_phi_light_K =
      Eigen::Matrix<double, 1, 4>::Zero();
  bool lqr_theta_phi_light_initialized = false;
  double last_u0_for_lqr_phi_light = 0.0;
  double last_theta0_for_lqr_phi_light = 0.0;
  double last_phi0_for_lqr_phi_light = 0.0;
  double last_lqr_phi_light_update_time = 0.0;

  // 低速MPC控制状态
  bool mpc_initialized = false;
  Eigen::Vector2d mpc_last_control_input = Eigen::Vector2d::Zero();
  double delta_cmd_lpf = 0.0;  // delta 一阶低通滤波输出
  bool delta_lpf_initialized = false;

  // 蠕动MPC控制状态
  double input_mpc_last_control_input = 0.0;  // 上一时刻的控制输入 F_xf
  bool input_mpc_initialized = false;

  // 新增：单输入F-LQR蠕动控制状态
  Eigen::Matrix<double, 1, 4> lqr_single_input_creep_K;  // 单输入蠕动控制LQR增益 (4x2矩阵)
  bool lqr_single_input_creep_initialized = false;
  double single_input_f_speed_integral = 0.0;  // 速度误差积分状态 z = ∫(u-u_ref)dt
  double actual_motor_force = 0.0;  // 实际电机驱动力

  //creep_lqr定值K
  Eigen::RowVector4d cached_lqr_k_single_input; 
  bool is_lqr_k_valid = false; // 标记增益是否已初始化

  //lqr力的积分和微分
  double F_xf_integral = 0.0;
  double F_xf_prev = 0.0;
  // 后驱蠕动 LQR 的离心侧倾角前馈滤波状态
  double centrifugal_roll_ff_filtered = 0.0;
  
  // MPC-ESO控制状态
  Eigen::Vector2d mpc_eso_last_control_input = Eigen::Vector2d::Zero();  // MPC-ESO上一时刻的控制输入 [δ, F_xf]
  bool mpc_eso_initialized = false;
  bool theta_integral_initialized = false;  // θ积分状态是否已初始化

  // MPC-ESO状态结构体
  struct MPCESOState {
    double p_hat;           // p的估计值
    double u_hat;           // u的估计值
    double f_p_hat;         // 对p方程的扰动估计
    double f_u_hat;         // 对u方程的扰动估计
    bool initialized;       // 是否已初始化
    
    MPCESOState() : p_hat(0.0), u_hat(0.0), f_p_hat(0.0), f_u_hat(0.0), initialized(false) {}
  };
  
  MPCESOState mpc_eso_state;  // MPC-ESO状态
  
  // 扰动预测状态结构体
  struct DisturbancePredictionState {
    // 滑动窗口历史数据
    std::deque<double> f1_history;  // f₁的历史数据
    std::deque<double> f2_history;  // f₂的历史数据
    std::deque<double> time_history;  // 时间历史
    
    // 辨识参数 [f₁, f₂, C₁, C₂, D₁, D₂]
    Eigen::VectorXd params;  // 6维向量
    bool params_valid;       // 参数是否有效
    
    // 辨识计数器
    int identification_counter;
    
    // 预测历史记录（用于可视化/调试）
    struct PredictionRecord {
      double time;
      Eigen::VectorXd theta;  // 参数向量
      std::vector<double> f_p_pred;  // f₁预测序列
      std::vector<double> f_u_pred;  // f₂预测序列
      double dt;
      int N_pred;
    };
    std::deque<PredictionRecord> prediction_history;
    
    // 构造函数
    DisturbancePredictionState() 
      : params(Eigen::VectorXd::Zero(6)), 
        params_valid(false), 
        identification_counter(0) {}
  };
  
  DisturbancePredictionState disturbance_prediction_state_;  // 扰动预测状态

  bool first_run = true; // 初始x
  bool phi_initialized = false;
  double phi_pi_integral = 0.0;  // phi误差的积分项
  double initial_phi = 0.0;  // 初始航向角，用于phi_pi_controller
};
// 控制器配置参数
struct ControlConfig
{
  std::string param_file_path;
  
  // 添加从文件加载参数的函数
  void load_from_file(const std::string& file_path);

  // 通用参数
  double ALPHA_D = 0.8;
  double MAX_STEER = 40.0 * M_PI / 180.0;  // 90度转弧度
  double WHEEL_RADIUS = 0.2335;            // 0.3;
  double DRIVE_GEAR_RATIO = 1.0;            // 发布RPM对应电机转速/轮端转速
  double DRIVE_RPM_SIGN = 1.0;              // 电机正方向到车辆+x方向的符号
  double MOTOR_RPM_DEADBAND = 0.2;          // RPM死区，保留低速蠕动信号
  double MOTOR_SPEED_FILTER_TAU = 0.05;     // 轮速低通时间常数 (s)
  double RELATIVE_POSITION_LIMIT = 2.0;     // 相对位置限幅 (m)
  double VELOCITY_ESTIMATE_LIMIT = 1.0;     // 速度估计限幅 (m/s)
  double MOTOR_DATA_TIMEOUT = 0.1;          // 后轮RPM反馈超时 (s)
  double STATIONARY_RPM_THRESHOLD = 0.5;    // 静止判定RPM阈值
  double STATIONARY_GYRO_THRESHOLD = 0.03;  // rad/s
  double STATIONARY_ACCEL_THRESHOLD = 0.15; // m/s^2
  double STATIONARY_CONFIRM_TIME = 0.2;     // s
  double POSITION_DEADBAND = 0.01;          // m
  double SPEED_DEADBAND = 0.005;            // m/s
  double PI_INTEGRAL_LEAK = 0.995;
  double MAX_TORQUE = 20.0;
  bool REAR_MOTOR_ENABLED = true;
  double REAR_MOTOR_TORQUE_SCALE = 1.0;
  double REAR_MOTOR_STATIC_FRICTION_TORQUE = 0.0;
  std::string DRIVE_MOTOR_CONTROL_MODE = "both";  // "front_only", "rear_only", "both"
  std::string CAN3_SENSOR_MODE = "imu";           // "imu" or "ins"
  bool EXPERIMENT_SAFETY_ENABLED = true;
  double SAFETY_MAX_ROLL_DEG = 8.0;
  double SAFETY_MAX_SPEED_MPS = 2.0;

  // 目标值
  double TARGET_THETA = 0.0;  // 目标侧倾角 (rad)
  double TARGET_PHI = 0.0;    // 目标航向角 (rad)
  std::string PHI_REFERENCE_MODE = "initial_phi";  // "initial_phi" or "target_phi"
  std::string VEHICLE_STATE_SOURCE = "imu";  // follows CAN3_SENSOR_MODE
  double TARGET_SPEED = 2.0;  // 调整目标速度为1.0 m/s，更适合平衡测试!!!

  // ADRC_CREEP目标侧倾角参考
  std::string CREEP_THETA_REFERENCE_MODE = "FIXED";  // "FIXED" 或 "ADAPTIVE_PI"
  double CREEP_POSITION_REFERENCE = 0.0;              // 当前相对位置目标 (m)
  double CREEP_THETA_FIXED = 0.0;                    // 固定目标角 (rad)
  double CREEP_THETA_RATE_MAX = 0.15;                // 目标角变化率上限 (rad/s)
  double CREEP_TD_WN = 8.0;                           // 三阶TD带宽
  double CREEP_K_X = 0.5;                             // 位置误差到速度参考增益
  double CREEP_U_REF_MAX = 0.3;                       // 速度参考限幅 (m/s)
  double CREEP_KP_THETA = 0.05;                       // 速度误差到目标角比例增益
  double CREEP_KI_THETA = 0.01;                       // 速度误差到目标角积分增益
  double CREEP_THETA_OFFSET_MAX = 0.035;              // 自适应目标角修正限幅 (rad)
  double CREEP_PI_INTEGRAL_MAX = 1.0;                 // PI积分状态限幅

  // 意图识别参数（旁路观测，不参与现有控制输出）
  bool INTENT_RECOGNITION_ENABLED = true;
  bool INTENT_CONTROL_ENABLED = false;
  int INTENT_WINDOW_SIZE = 10;
  double INTENT_MAX_DT = 1.5;
  double INTENT_LAMBDA = 0.0;
  double INTENT_U_REF = 1.0;
  double INTENT_THETA_REF_DEG = 3.0;
  double INTENT_DELTA_THETA_REF_DEG = 0.6;
  double INTENT_P_REF_DEG_S = 6.0;
  double INTENT_DELTA_DOT_REF_DEG_S = 15.0;
  double INTENT_ROLL_INT_REF_DEG_S = 6.0;
  double INTENT_K_THETA = 1.0;
  double INTENT_K_DELTA_THETA = 1.0;
  double INTENT_K_P = 1.0;
  double INTENT_K_DELTA_DOT = 1.0;
  double INTENT_K_F = 1.0;
  bool INTENT_PUBLISH_ZERO_FOR_NATURAL = true;
  bool INTENT_FILTER_ENABLED = true;
  double INTENT_ROLL_FILTER_TAU_SEC = 0.18;
  double INTENT_RATE_FILTER_TAU_SEC = 0.12;
  double INTENT_DELTA_DOT_FILTER_TAU_SEC = 0.08;
  double INTENT_HISTORY_SEC = 2.0;
  double INTENT_GUARD_SEC = 0.3;
  double INTENT_WINDOW_SEC = 0.8;
  double INTENT_ONSET_THRESHOLD_DEG = 0.5;
  double INTENT_PEAK_THRESHOLD_DEG = 3.0;
  double INTENT_RATE_THRESHOLD_DEG_S = 6.0;
  double INTENT_MIN_DURATION_SEC = 0.12;
  double INTENT_CLASSIFIER_THRESHOLD = 0.40;
  double INTENT_LARGE_ROLL_THRESHOLD_DEG = 3.0;
  double INTENT_LARGE_ROLL_RATE_THRESHOLD_DEG_S = 7.0;
  double INTENT_LARGE_ROLL_SIGN_CONSISTENCY = 0.50;
  double INTENT_LARGE_ROLL_SCORE_FLOOR = 0.75;
  double INTENT_MIN_HISTORY_READY_SEC = 1.2;
  double INTENT_MIN_BASELINE_COVERAGE = 0.55;
  double INTENT_HOLD_TIME_REF_SEC = 0.8;
  double INTENT_SUSTAINED_INTEGRAL_REF_DEG_S = 1.2;
  double INTENT_SIGN_DEADBAND_DEG = 0.2;
  double INTENT_DURATION_WEIGHT = 0.35;
  double INTENT_SAME_SIDE_WEIGHT = 0.25;
  double INTENT_INTEGRAL_WEIGHT = 0.25;
  double INTENT_STABILITY_WEIGHT = 0.10;
  double INTENT_RATE_WEIGHT = 0.05;
  double INTENT_ROLL_WEIGHT = 0.05;
  double INTENT_SHAKE_PENALTY_WEIGHT = 0.30;
  double INTENT_SHOCK_PENALTY_WEIGHT = 0.10;
  bool INTENT_TARGET_HEADING_ENABLED = true;
  double INTENT_TARGET_HEADING_GAIN_DEG_S = 80.0;
  double INTENT_TARGET_HEADING_INTEGRAL_GAIN_DEG_S = 50.0;
  double INTENT_TARGET_HEADING_MAX_RATE_DEG_S = 110.0;
  double INTENT_TARGET_HEADING_DEADBAND = 0.02;
  double INTENT_TARGET_HEADING_INTEGRAL_TRIGGER = 0.15;
  double TARGET_HEADING_TIMEOUT_SEC = 0.2;
  std::string INTENT_VALUE_TOPIC = "/angleroll_intent";
  std::string INTENT_UNFILTERED_VALUE_TOPIC = "/angleroll_intent_unfiltered";
  std::string INTENT_TARGET_HEADING_TOPIC = "/target_heading";
  std::string INTENT_INTEGRAL_TOPIC = "/angleroll_intent_integral";
  
  // 动态速度调整参数
  double INITIAL_TARGET_SPEED = 2.0;        // 初始目标速度 (m/s)
  double FINAL_TARGET_SPEED = 1.0;          // 最终目标速度 (m/s)
  double SPEED_CHANGE_START_TIME = 999999.0;    // 速度变化开始时间 (秒) 
  double SPEED_CHANGE_DURATION = 10.0;       // 速度变化持续时间 (秒) 
  
  // 速度PID参数
  double SPEED_KP = 120.0; //原为500，速度超调严重
  double SPEED_KI = 12.0;
  double SPEED_KD = 25.0;

  double TILT_S_KP = -20.0;
  double TILT_S_KI = -1.0;
  double TILT_S_KD = -5.0;

  // TUDO: NEW---------- 侧倾角转向环 ADRC ----------
  std::string TILT_S_CTRL_MODE = "PID";  // 'PID' 或 'ADRC'
  double TILT_S_ADRC_B0 = -0.74;  // 估计增益  外环调B0，目标：无震荡、无超调 -0.55
  double TILT_S_ADRC_WC = 10.0;   // 控制带宽
  double TILT_S_ADRC_WO = 50.0;   // 观测器带宽
  
  //侧倾角转向环 ADRC ----------
  std::string second_order_CTRL_MODE = "ADRC"; 
  double second_order_ADRC_B0 = -8.0;  // 估计增益 
  double second_order_ADRC_WC = 7.5;   // 控制带宽
  double second_order_ADRC_WO = 20.0;   // 观测器带宽

  double second_order_ADRC_B0_creep = -8.0;  // 估计增益 
  double second_order_ADRC_B0_creep_f = -8.0;  // 前向驱动力为正时的估计增益
  double second_order_ADRC_B0_creep_r = -8.0;  // 后向驱动力为负时的估计增益
  double second_order_ADRC_WC_creep  = 7.5;   // 控制带宽
  double second_order_ADRC_WO_creep  = 20.0;   // 观测器带宽

  // 侧倾角位置环 ADRC 
  double POSITION_ADRC_WO = 10.0;      // 位置 ESO 观测器带宽
  double POSITION_ADRC_WC = 5.0;       // 位置控制器带宽
  double POSITION_ADRC_B0 = 1.0;       // 位置系统参数
  double POS_KP = 0.5;                 // 位置比例增益
  double POS_KI = 0.01;                // 位置积分增益
  double POS_FEEDBACK_GAIN = 0.1;      // 位置反馈增益
  double MAX_SPEED = 1.0;                // 最大速度 (m/s)

  // ========== 新增：ADRC控制器跟踪一阶系统阶跃信号测试 ==========    
    // 定义测试参数
  double test_mode_step_time = 1.0;      // 阶跃信号施加时间 (秒)
  double test_mode_step_amplitude = 1.0; // 阶跃信号幅值
  double test_mode_tau = 0.5;            // 一阶系统时间常数 (秒)
    
  // ADRC控制器参数
  double test_mode_ADRC_B0 = 0.5;
  double test_mode_ADRC_WO = 1.0;  // 比例增益
  double test_mode_ADRC_WC = 0.5;  // 积分增益


  static double y_prev;        // 系统输出
  static double z1 ;            // ESO: 估计输出
  static double z2 ;            // ESO: 估计总扰动
  static double u_prev;        // 上一时刻控制输入
  static int print_counter;
  static double integral_error;

  double PHI_PI_KP = 0.2;               // PI控制器比例增益
  double PHI_PI_KI = 0.05;              // PI控制器积分增益
  double MAX_THETA_CORRECTION = 1.0 * M_PI / 180.0;  // 最大修正角度，1度

  // 物理参数
  double MASS = 131.0;
  double GRAVITY = 9.81;

  // 实车数据
  double MODEL_I_XX = 5.95352;  // 使用整车的转动惯量 单位 km/m2
  double MODEL_I_ZZ = 50.0;
  double MODEL_H = 0.3467;      // 重心高度 单位 m
  double MODEL_L_F = 0.6985;    // 质心到前轮的距离 单位 m
  double MODEL_L_R = 0.66403;
  double MODEL_C_ALPHA_F =
      -3151.0;  // 前轮侧偏刚度 单位 N/rad
                // 由轮胎坐标系有关符号规定可知，负的侧偏力产生正的侧偏角，因此侧偏刚度为负值
  
  // ---------- LQR for Theta Integral Control ----------
  Eigen::Matrix4d LQR_Q_THETA_INTEGRAL;  // Q矩阵，对应[θ, p, u, z] (z=∫θdt)
  Eigen::Matrix2d LQR_R_THETA_INTEGRAL;  // R矩阵，对应[F_xf, δ] (直接控制)

  // ---------- LQR for Theta-Phi Light Control ----------
  Eigen::Matrix4d LQR_Q_THETA_PHI_LIGHT =
      (Eigen::Matrix4d() <<
          500000.0, 0.0, 0.0, 0.0,
          0.0, 4000.0, 0.0, 0.0,
          0.0, 0.0, 200000.0, 0.0,
          0.0, 0.0, 0.0, 2500.0).finished();
  Eigen::Matrix<double, 1, 1> LQR_R_THETA_PHI_LIGHT =
      (Eigen::Matrix<double, 1, 1>() << 15.0).finished();
  
    // ---------- MPC Parameters for Theta Integral Control ----------
  // 状态顺序: [Z, theta, p, u]
  // 控制输入顺序: [delta, F_xf]
  bool roll_heading_control_enabled = false;
  std::string roll_mpc_algorithm = "MPC";
  double roll_tcn_correction_limit = 5.0, roll_tcn_correction_rate = 25.0;
  double roll_q_theta = 100000, roll_q_p = 4000, roll_r = 3000, roll_eso_bandwidth = 5;
  decoupled_mpc::Settings MPC_ROLL_DECOUPLED;  // Independent diagnostic mode.
  int MPC_PREDICTION_HORIZON = 15;       // 预测时域 N
  int MPC_CONTROL_HORIZON = 4;           // 控制时域 M
  Eigen::Matrix4d MPC_Q_THETA_INTEGRAL = (Eigen::Matrix4d() << 
      4000.0, 0.0, 0.0, 0.0,             // Z权重 (θ积分) - 值越大，控制器越重视
      0.0, 40000.0, 0.0, 0.0,           // θ权重 
      0.0, 0.0, 4000.0, 0.0,             // p权重 
      0.0, 0.0, 0.0, 20.0                // u权重 
  ).finished();
  
  Eigen::Matrix2d MPC_R_THETA_INTEGRAL = (Eigen::Matrix2d() << 
      300.0, 0.0,                         // δ权重 - 值越大，控制器越倾向于使用较小控制量
      0.0, 0.3                           // F_xf权重 - 
  ).finished();
  
  // 控制增量权重矩阵
  Eigen::Matrix2d MPC_RD_THETA_INTEGRAL = (Eigen::Matrix2d() << 
      30000.0, 0.0,                         // Δδ权重 - 值越大，控制器越倾向于平滑改变控制量
      0.0, 0.1                           // ΔF_xf权重 - 
  ).finished();

  double DELTA_LPF_ALPHA = 0.5;  // delta滤波系数，0.05 ~ 0.15 推荐
  bool STEERING_COMMAND_DELAY_ENABLED = false;  // 是否启用转向电机指令纯延迟
  double STEERING_COMMAND_DELAY_SEC = 0.0;      // 转向电机指令纯延迟时间 (s)
  bool STEERING_COMMAND_FIRST_ORDER_ENABLED = false;  // 是否启用转向电机指令一阶惯性
  double STEERING_COMMAND_FIRST_ORDER_TAU_SEC = 0.0;  // 转向电机指令一阶惯性时间常数 (s)
  
  // 约束参数，暂时不使用
  double MPC_MAX_F_XF = 214.0;           // 最大前轮驱动力 (N)
  double MPC_MIN_F_XF = -214.0;          // 最小前轮驱动力 (N)
  double MPC_MAX_DELTA_F_XF = 50.0;      // 最大前轮驱动力变化率 (N/step)
  double MPC_MAX_DELTA_STEER = 0.2;      // 最大转向角变化率 (rad/step)

  // ---------- LQR for Single Input F-LQR Creep Control ----------
  // Q矩阵参数
  Eigen::Matrix4d SINGLE_INPUT_F_LQR_Q = (Eigen::Matrix4d() <<
      200000.0, 0.0, 0.0, 0.0,
      0.0, 100000.0, 0.0, 0.0,
      0.0, 0.0, 300000.0, 0.0,
      0.0, 0.0, 0.0, 0.1).finished();  // Q矩阵，对应[θ, p, u, z]
  double target_theta_now_data = -1.4;//-2.85 v4 and -1.75 v5;
  // R矩阵参数
  double SINGLE_INPUT_F_LQR_R = 5.0;        // R矩阵，对应[F_xf] (单输入)

  // 其他参数
  double SINGLE_INPUT_F_LQR_DELTA_BIAS = 38.0 * M_PI / 180.0;  // 基线转向角偏置 (rad)
  double SINGLE_INPUT_F_LQR_SLOW_STEER_KS = 0.0;   // 慢舵角环增益 ks
  double SINGLE_INPUT_F_LQR_SLOW_STEER_KSP = 0.0;  // 慢舵角环微分增益 ksp
  double SINGLE_INPUT_F_LQR_TARGET_SPEED = 0.0;    //原：-0.43;    // 目标速度 (m/s)
  double SINGLE_INPUT_F_LQR_DRAG_COEFF = 5.0;       // 阻力系数 cd
  double SINGLE_INPUT_F_LQR_REVERSE_FORCE_SCALE = 1.2;  // 后向驱动力放大系数
  bool CENTRIFUGAL_COMPENSATION_ENABLED = true;
  double CENTRIFUGAL_COMPENSATION_GAIN = 0.5;
  double CENTRIFUGAL_COMPENSATION_MIN_SPEED_MPS = 0.15;
  double CENTRIFUGAL_COMPENSATION_MAX_ROLL_DEG = 5.0;
  double CENTRIFUGAL_COMPENSATION_FILTER_TAU_SEC = 0.15;
  double CENTRIFUGAL_COMPENSATION_SIGN = 1.0;
 
  // ---------- MPC Parameters for single input  Control ----------
  // 状态顺序: [Z, theta, p, u]
  // 控制输入顺序: [delta, F_xf]
  int MPC_PREDICTION_HORIZON_input = 30;       // 预测时域 N
  int MPC_CONTROL_HORIZON_input = 5;           // 控制时域 M
  Eigen::Matrix4d MPC_Q_SINGLE_INPUT = (Eigen::Matrix4d() << 
      900000.0, 0.0, 0.0, 0.0,             // Z权重 (θ积分) - 对应原来的z权重
      0.0, 1800000.0, 0.0, 0.0,           // θ权重 - 对应原来的theta权重 160000
      0.0, 0.0, 1600000.0, 0.0,             // p权重 - 对应原来的p权重
      0.0, 0.0, 0.0, 0.1              // u权重 - 对应原来的u权重
  ).finished();

  double SINGLE_INPUT_F_MPC_R = 1.0;        // R矩阵，对应[F_xf] (单输入)

  // 控制增量权重矩阵
  double SINGLE_INPUT_F_MPC_Rd = 0.1;
  
  // ---------- 积分死区参数 ----------
  double THETA_INTEGRAL_DEADZONE = 0.01;  // theta积分死区，单位：度（在±3度内不累积积分）

  // ---------- MPC-ESO Parameters ----------
  bool MPC_ESO_ENABLED = true;                    // 是否启用MPC-ESO
  double MPC_ESO_WO = 15.0;                       // ESO观测器带宽
  bool MPC_ESO_ADAPTIVE_GAIN = false;             // 是否启用自适应增益
  double MPC_ESO_ADAPTIVE_ERROR_THRESHOLD_P = 10.0;  // p的误差阈值（度/秒）
  double MPC_ESO_ADAPTIVE_ERROR_THRESHOLD_U = 0.1;   // u的误差阈值（m/s）
  double MPC_ESO_DISTURBANCE_LIMIT_P = 500.0;    // p方程扰动上限（度/秒²）
  double MPC_ESO_DISTURBANCE_LIMIT_U = 1.0;      // u方程扰动上限（m/s²）
  double MPC_ESO_COMPENSATION_START_TIME = 2.5;  // 扰动补偿开始时间（秒）
  double MPC_ESO_COMPENSATION_TRANSITION_TIME = 0.5;  // 扰动补偿过渡时间（秒）
  
  // 扰动补偿方法选择
  std::string MPC_ESO_METHOD = "PARAMETRIC_PREDICTION";  // "FEEDFORWARD", "PARAMETRIC_PREDICTION", "NONE"
  
  // 参数化扰动预测参数
  int MPC_ESO_PARAM_WINDOW_SIZE = 10;              // 滑动窗口大小
  int MPC_ESO_PARAM_IDENTIFICATION_INTERVAL = 1;   // 参数辨识间隔（每N步辨识一次）
  double MPC_ESO_PARAM_REGULARIZATION = 1.0e-6;    // 正则化系数
  double MPC_ESO_PARAM_OMEGA = 5.0;                // 衰减率ω（0表示使用ESO带宽）
  bool MPC_ESO_USE_PREDICTION_IN_MPC = true;       // 是否将预测用于MPC控制
  
  // 终端代价参数
  bool MPC_ESO_USE_TERMINAL_COST = true;           // 是否使用终端代价
  std::string MPC_ESO_TERMINAL_COST_METHOD = "DARE";  // "DARE", "SCALED_Q", "ADAPTIVE"
  double MPC_ESO_TERMINAL_COST_SCALE = 10.0;       // 当method="SCALED_Q"时使用的缩放因子
  double MPC_ESO_TERMINAL_COST_ADAPTIVE_MIN = 5.0; // 自适应方法的最小倍数
  double MPC_ESO_TERMINAL_COST_ADAPTIVE_MAX = 20.0; // 自适应方法的最大倍数
  
  // MPC-ESO专用权重矩阵（独立于普通MPC）
  int MPC_ESO_PREDICTION_HORIZON = 15;       // MPC-ESO预测时域 N
  int MPC_ESO_CONTROL_HORIZON = 4;           // MPC-ESO控制时域 M
  Eigen::Matrix4d MPC_ESO_Q_THETA_INTEGRAL = (Eigen::Matrix4d() << 
      50.0, 0.0, 0.0, 0.0,                   // Z权重 (θ积分)
      0.0, 10000.0, 0.0, 0.0,                // θ权重 
      0.0, 0.0, 360.0, 0.0,                  // p权重 
      0.0, 0.0, 0.0, 10.0                    // u权重 
  ).finished();
  
  Eigen::Matrix2d MPC_ESO_R_THETA_INTEGRAL = (Eigen::Matrix2d() << 
      5000.0, 0.0,                           // δ权重
      0.0, 1.0                               // F_xf权重
  ).finished();
  
  Eigen::Matrix2d MPC_ESO_RD_THETA_INTEGRAL = (Eigen::Matrix2d() << 
      100.0, 0.0,                            // Δδ权重
      0.0, 0.1                               // ΔF_xf权重
  ).finished();

  // ---------- 模式选择 ----------
  std::string TILT_FULL_CTRL_MODE =
      "MPC_THETA_INTEGRAL";  // "MODE_CHANGE", "LQR_THETA_INTEGRAL", "SINGLE_INPUT_F_LQR_CREEP" 或 "MPC_THETA_INTEGRAL","MPC_SINGLE_INPUT"

private:
  void load_from_file_impl(const std::string& file_path);
};

// 机器人状态结构体
struct RobotState
{
  double u = 0.0;        // 纵向速度
  double v = 0.0;        // 横向速度   无
  double r = 0.0;        // 绕z轴偏航角速度
  double phi = 0.0;      // 绕z轴偏航角
  double theta = 0.0;    // 侧倾角
  double p = 0.0;        // 侧倾角速度
  double x = 0.0;        // x位置  无
  double y = 0.0;        // y位置  无
  double delta = 0.0;    // 转向角
  double p_delta = 0.0;  // 转向角速度
  double F_xf = 0.0;     // 前轮驱动力
};

class BalanceController : public rclcpp::Node
{
public:
  BalanceController();
  ~BalanceController() override;

  //静态力
  static double F_50ms;
  static int N_50ms;

private:
  enum class VehicleStateSource
  {
    INS,
    IMU
  };

  rclcpp::TimerBase::SharedPtr param_reload_timer_;
    std::time_t last_param_file_modified_time_;
    std::string param_file_path_;
    
    void periodic_param_check();
  
  // pygame
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr param_reload_service_;
    
  // 重新加载参数的函数
  void reload_parameters_from_file();
  void param_reload_service_callback(
      const std_srvs::srv::Trigger::Request::SharedPtr request,
      std_srvs::srv::Trigger::Response::SharedPtr response);
  rcl_interfaces::msg::SetParametersResult parameters_callback(
      const std::vector<rclcpp::Parameter>& parameters);
  void sync_runtime_parameters_from_config();
  double get_heading_reference(const RobotState& state);
  void target_heading_callback(const std_msgs::msg::Float64::SharedPtr msg);
  void publish_intent_input(const RobotState& state, double dt);
  void notify_parameter_reload();
  bool set_vehicle_state_source(const std::string& source);
  bool is_active_vehicle_state_source(VehicleStateSource source) const;
  bool uses_creep_wheel_odometry() const;
  bool has_active_vehicle_state_data() const;
  const char* vehicle_state_source_name() const;
  void publish_motor_command(double F_x, double delta_cmd,
                             double current_time, bool control_enabled);
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr
      on_set_parameters_callback_handle_;

  // 前轮驱动力滤波器
  double filtered_F_xf_ = 0.0;
  double filtered_F_xr_ = 0.0;
  double speed_measurement_filtered_ = 0.0;
  double speed_control_previous_ = 0.0;

  // 侧倾控制转向 PID
  double tilt_s_int = 0.0;
  double tilt_s_prev_e = 0.0;
  double tilt_s_d_filt = 0.0;

  // TUDO: NEW ── 侧倾角转向环 ADRC (二阶 ESO) ──
  double tilt_s_z1 = 0.0;          // 估计 δ
  double tilt_s_z2 = 0.0;          // 估计 δ̇
  double tilt_s_last_delta = 0.0;  // 上次 δ_cmd

  // 回调函数
  void imu_data_callback(const can_msgs::msg::Imudata::SharedPtr msg);
  void euler_data_callback(const geometry_msgs::msg::Vector3Stamped::SharedPtr msg);
  void ins_data_callback(const can_msgs::msg::Insdata::SharedPtr msg);
  void eps_feedback_callback(const can_msgs::msg::Epsvcu::SharedPtr msg);
  void mcu_feedback_callback(const can_msgs::msg::Mcuvcu::SharedPtr msg);
  void rear_wheel_rpm_callback(const std_msgs::msg::Float64::SharedPtr msg);
  void control_timer_callback();

  // IMU模式下的后轮RPM里程计
  void update_wheel_imu_odometry(double dt);
  bool detect_vehicle_stationary() const;
  void reset_relative_odometry();

  // 控制算法函数
  std::pair<double, double> my_combined_controller(const RobotState& state,
                                                   double dt = 0.01);
  std::pair<double, double> tilt_controller(const RobotState& state, double dt);

  double speed_controller(const RobotState& state, double F_xf, double dt);

  // 子控制器函数
  double tilt_s_adrc(const RobotState& state, double dt);
  double second_order_adrc(double theta_cmd, double theta_now, double dt);
  double second_order_adrc_creep(double theta_cmd, double theta_now, double dt,
                                 double theta_cmd_dot = 0.0,
                                 double theta_cmd_dot_dot = 0.0);
  double compute_creep_theta_reference(const RobotState& state, double dt);
  double phi_pi_controller(const RobotState& state, double dt);

  std::pair<double, double> theta_integral_lqr_discrete(const RobotState& state, double F_xf_PID, double dt);
  std::pair<double, double> theta_phi_lqr_light_discrete(const RobotState& state, double F_xf_PID, double dt);
  // Steering only (rad). Longitudinal PID remains in the mode dispatcher.
  double decoupled_roll_mpc_discrete(const RobotState& state, double dt);
  std::pair<double, double> theta_integral_mpc_discrete(const RobotState& state, double F_xf_PID, double dt);
  std::pair<double, double> theta_integral_mpc_eso_discrete(const RobotState& state, double theta_cmd, double F_xf_PID, double dt);
  std::pair<double, double> single_input_f_lqr_creep_controller(const RobotState& state, double dt);
  std::pair<double, double> single_input_f_lqr_creep_controller_MPC(const RobotState& state, double dt);
  
  // MPC-ESO辅助函数
  std::tuple<double, double, double, double> theta_integral_eso_update(
      const RobotState& state,
      const Eigen::Vector2d& u_control_deviation,
      double dt,
      const std::map<std::string, double>& work_point_params,
      double u0);
  
  // 扰动预测辅助函数
  bool parametric_disturbance_identification(
      const std::deque<double>& f1_history,
      const std::deque<double>& f2_history,
      double dt,
      double A_34,
      double omega,
      Eigen::VectorXd& theta_out);
  
  void parametric_disturbance_prediction(
      const Eigen::VectorXd& theta,
      double dt,
      int N_pred,
      double A_34,
      double omega,
      Eigen::MatrixXd& f_pred_out);
  
  double compute_compensation_weight(
      double current_time,
      double start_time,
      double transition_time);
  
  // 工具函数
  void init_controllers();
  void sync_vehicle_params_from_config();
  void reset_all_states();
  std::tuple<double, double, double> quaternion_to_euler(double x, double y,
                                                         double z, double w);
  double get_time_seconds();
  double get_dynamic_target_speed(double current_time);  // 动态目标速度计算
  double normalize_angle(double angle);
  double apply_steering_command_delay(double command_angle_deg,
                                      double current_time_sec);
  double apply_steering_command_first_order(double command_angle_deg,
                                            double current_time_sec);

  // 添加用于数值微分的成员变量
  double prev_phi_;           // 上一次的横滚角 (phi)
  double prev_theta_;         // 上一次的俯仰角 (theta)
  rclcpp::Time prev_time_;     // 上一次测量的时间戳
  bool first_update_;         // 标记是否是第一次更新，避免初始除零错误

  // 添加用于回调时间测量的变量
  std::chrono::steady_clock::time_point last_callback_time_;  // 上次回调时间点



  
  // 添加clamp函数声明
  template <typename T>
  constexpr const T& clamp(const T& v, const T& lo, const T& hi)
  {
    return (v < lo) ? lo : (hi < v) ? hi : v;
  }

  // CARE求解函数
  Eigen::Matrix2d solve_continuous_are(const Eigen::Matrix2d& A,
                                       const Eigen::Matrix2d& B,
                                       const Eigen::Matrix2d& Q,
                                       const Eigen::Matrix2d& R);

  // 新增：离散时间代数Riccati方程求解器
  Eigen::Matrix2d solve_discrete_are(const Eigen::Matrix2d& A,
                                     const Eigen::Matrix2d& B,
                                     const Eigen::Matrix2d& Q,
                                     const Eigen::Matrix2d& R);

  // 添加新的重载版本
  Eigen::Matrix3d solve_discrete_are(const Eigen::Matrix3d& A,
                                     const Eigen::Matrix<double, 3, 2>& B,
                                     const Eigen::Matrix3d& Q,
                                     const Eigen::Matrix2d& R);
                                     
  Eigen::Matrix4d solve_discrete_are(const Eigen::Matrix4d& A,
                                     const Eigen::Matrix<double, 4, 2>& B,
                                     const Eigen::Matrix4d& Q,
                                     const Eigen::Matrix2d& R);
                                     
  Eigen::Matrix4d solve_discrete_are(const Eigen::Matrix4d& A,
                                     const Eigen::Matrix<double, 4, 1>& B,
                                     const Eigen::Matrix4d& Q,
                                     const Eigen::Matrix<double, 1, 1>& R);
                                     
  // 新的CARE求解方法
  Eigen::Matrix2d solve_are_hamiltonian_schur(const Eigen::Matrix2d& A,
                                              const Eigen::Matrix2d& B,
                                              const Eigen::Matrix2d& Q,
                                              const Eigen::Matrix2d& R);

  Eigen::Matrix2d solve_are_newton_kleinman(const Eigen::Matrix2d& A,
                                            const Eigen::Matrix2d& B,
                                            const Eigen::Matrix2d& Q,
                                            const Eigen::Matrix2d& R);

  Eigen::Matrix2d solve_are_simplified_numerical(const Eigen::Matrix2d& A,
                                                 const Eigen::Matrix2d& B,
                                                 const Eigen::Matrix2d& Q,
                                                 const Eigen::Matrix2d& R);

  // 辅助函数
  Eigen::Matrix2d solve_lyapunov_equation(const Eigen::Matrix2d& A,
                                          const Eigen::Matrix2d& Q);


  // 坐标变换
  std::array<double, 3> cross_product(const std::array<double, 3>& a,
                                      const std::array<double, 3>& b);

  // 订阅imu数据、欧拉角及电机反馈数据
  rclcpp::Subscription<can_msgs::msg::Epsvcu>::SharedPtr eps_feedback_subscriber_;
  rclcpp::Subscription<can_msgs::msg::Mcuvcu>::SharedPtr mcu_feedback_subscriber_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr rear_wheel_rpm_subscriber_;
  bool precise_rear_rpm_received_{false};

  /// 最近一次 EPS 转角（度），供 MCU 回调里打日志或与轮速对齐
  double cached_eps_actual_angle_{0.0};
  double cached_front_wheel_angular_vel_{0.0};
  double cached_rear_wheel_angular_vel_{0.0};
  bool front_wheel_feedback_received_{false};
  bool rear_wheel_feedback_received_{false};
  rclcpp::Subscription<can_msgs::msg::Imudata>::SharedPtr imu_data_subscriber_;
  rclcpp::Subscription<geometry_msgs::msg::Vector3Stamped>::SharedPtr euler_data_subscriber_;
  rclcpp::Subscription<can_msgs::msg::Insdata>::SharedPtr ins_data_subscriber_;
 
  // VCU控制指令发布器
  rclcpp::Publisher<can_msgs::msg::Motorcommands>::SharedPtr motor_commands_publisher_;
  rclcpp::TimerBase::SharedPtr control_timer_;
  
  // 发布状态数据
  rclcpp::Publisher<can_msgs::msg::RobotState>::SharedPtr robot_state_publisher_;

  // 与独立意图识别节点之间的内部接口
  rclcpp::Publisher<can_msgs::msg::IntentInput>::SharedPtr intent_input_publisher_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr target_heading_subscriber_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr parameter_reload_publisher_;
  bool target_heading_valid_ = false;
  double target_heading_rad_ = 0.0;
  double target_heading_receive_time_sec_ = -1.0;

  // 发布ADRCTEST测试数据
  rclcpp::Publisher<can_msgs::msg::AdrcTest>::SharedPtr adrc_test_publisher_;

  // 发布ESO爬行状态测试数据
  rclcpp::Publisher<can_msgs::msg::AdrcTest>::SharedPtr eso_creep_publisher_;

  // 发布自适应蠕动 ADRC 的参考生成和 ESO 诊断数据
  rclcpp::Publisher<can_msgs::msg::AdaptiveAdrcData>::SharedPtr adaptive_adrc_publisher_;

  // 发布二阶ADRC ESO观测结果
  rclcpp::Publisher<can_msgs::msg::AdrcTest>::SharedPtr second_order_eso_publisher_;

  // 发布MPC-ESO扰动估计（强语义消息）
  rclcpp::Publisher<can_msgs::msg::MpcEsoEstimate>::SharedPtr mpc_eso_estimate_publisher_;

  // 发布MPC-ESO在预测时域内实际使用的扰动序列（强语义消息）
  rclcpp::Publisher<can_msgs::msg::MpcEsoPrediction>::SharedPtr mpc_eso_sequence_publisher_;

  // 轮速数据存储结构体
  struct WheelSpeedsData
  {
    double wheel_f_angular_vel = 0.0;
    double wheel_r_angular_vel = 0.0;
    bool wheel_f_angular_vel_valid = false;
    bool wheel_r_angular_vel_valid = false;
    rclcpp::Time last_update_time;
  };

  struct WheelImuOdometry
  {
    double motor_rpm_raw = 0.0;
    double motor_rpm_signed = 0.0;
    double wheel_rpm = 0.0;
    double wheel_speed_raw = 0.0;
    double speed_estimate = 0.0;
    double relative_position = 0.0;
    double stationary_time = 0.0;
    bool motor_data_valid = false;
    bool stationary_detected = false;
    rclcpp::Time last_update_time;
  };

  // 成员变量
  std::unique_ptr<VehicleVyObserver> vy_observer_;
  std::unique_ptr<eso_tcn_roll::Model> online_roll_model_;
  int64_t roll_imu_ns_ = 0, roll_eps_ns_ = 0, roll_rear_ns_ = 0, roll_tick_ns_ = 0;
  std::optional<double> published_eps_rad_;
  bool roll_command_valid_ = false;
  bool roll_heading_active_ = false;
  struct RearRpmSample { double rpm = 0; int64_t stamp_ns = 0; };
  RearRpmSample precise_roll_rpm_, mcu_roll_rpm_;
  void update_roll_speed(int64_t tick);
  void configure_roll_model();
  double online_roll_step(const RobotState& state, double dt, double& theta_reference);
  std::unique_ptr<PureEpsBench> pure_bench_;
  void pure_eps_bench_tick();
  RobotState robot_state_;
  RobotState imu_intent_state_;
  bool imu_intent_state_received_ = false;
  decoupled_mpc::Controller decoupled_roll_mpc_;
  ControlStates control_states_;
  ControlConfig config_;

  // 主电机（0x203，前轮驱动）相关状态
  uint8_t motor203_heartbeat_counter_ = 0;  // 心跳计数器（0~15循环）

  // 后轮电机（0x207）相关状态
  uint8_t rear_motor_heartbeat_counter_ = 0;

  // 辅助电机（0x213，转向电机）相关状态
  uint8_t motor213_heartbeat_counter_ = 0;  // 心跳计数器（0~15循环）
  std::deque<std::pair<double, double>> steering_command_delay_buffer_;
  bool steering_command_first_order_initialized_ = false;
  double steering_command_first_order_output_deg_ = 0.0;
  double steering_command_first_order_last_time_sec_ = 0.0;

  // 控制模式常量定义（与底层驱动匹配）
  const uint8_t MODE_TORQUE = 2;   // 力矩模式（驱动电机用）
  const uint8_t MODE_ANGLE = 1;    // 转角模式（辅助电机用）

  // 车辆参数
  VehicleParams vehicle_params_;
  WheelSpeedsData wheel_speeds_data_;  // 新增轮速数据存储
  WheelImuOdometry odometry_;
  double last_rear_rpm_time_sec_ = -1.0;
  double held_creep_theta_command_ = 0.0;

  // 时间相关
  std::chrono::steady_clock::time_point start_time_;
  double last_time_ = 0.0;

  // 欧拉角
  double roll_, pitch_, yaw_;
  bool ins_data_received_ = false;
  bool imu_data_received_ = false;
  VehicleStateSource vehicle_state_source_ = VehicleStateSource::INS;

  // IMU到base_link的坐标变换相关
  std::array<double, 3> imu_to_base_offset_;         // IMU相对于base_link的位置偏移
  std::array<double, 3> previous_angular_velocity_;  // 用于计算角加速度
  rclcpp::Time previous_time_;                       // 用于计算时间差

  // 车辆倾倒判断
  bool vehicle_is_falling_ = false;
  // base_link的运动状态
  struct
  {
    std::array<double, 3> euler_angles = { 0.0, 0.0, 0.0 };      // roll, pitch, yaw
    std::array<double, 3> angular_velocity = { 0.0, 0.0, 0.0 };  // wx, wy, wz
    std::array<double, 3> linear_acceleration = { 0.0, 0.0, 0.0 };  // ax, ay, az
  } base_link_state_;
};

}  // namespace balance_assist_controller

#endif  // BALANCE_ASSIST_CONTROLLER__BALANCE_CONTROLLER_HPP_
