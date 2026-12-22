#include "balance_assist_controller/balance_controller.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <filesystem>
#include <stdexcept>
#include <sys/stat.h>
#include <vector>

#include <yaml-cpp/yaml.h>
#include "online_roll_model.hpp"

using namespace Eigen;

namespace balance_assist_controller
{

void ControlConfig::load_from_file(const std::string& file_path)
{
  // Parse on a copy: a late conversion error cannot partially update live gains.
  ControlConfig candidate = *this;
  candidate.load_from_file_impl(file_path);
  if (candidate.TILT_FULL_CTRL_MODE == "MPC_ROLL_DECOUPLED") {
    const decoupled_mpc::Model model{candidate.MASS, candidate.GRAVITY,
        candidate.MODEL_H, candidate.MODEL_I_XX, candidate.MODEL_C_ALPHA_F,
        candidate.MAX_STEER, candidate.MODEL_C_ALPHA_F,
        candidate.MODEL_L_F, candidate.MODEL_L_R};
    // The current adapter fixes vy/r=0; validate reference feasibility before
    // committing configuration, without constructing nodes or reading CAN.
    if (!decoupled_mpc::valid_settings(candidate.MPC_ROLL_DECOUPLED) ||
        !decoupled_mpc::linearize(candidate.TARGET_THETA, 0.01, model, {}).valid ||
        candidate.DRIVE_MOTOR_CONTROL_MODE != "rear_only" || !candidate.REAR_MOTOR_ENABLED ||
        !std::isfinite(candidate.WHEEL_RADIUS) || candidate.WHEEL_RADIUS <= 0.0 ||
        !std::isfinite(candidate.MAX_TORQUE) || candidate.MAX_TORQUE < 0.0 ||
        !std::isfinite(candidate.SPEED_KP) || !std::isfinite(candidate.SPEED_KI) ||
        !std::isfinite(candidate.SPEED_KD) ||
        !std::isfinite(candidate.REAR_MOTOR_TORQUE_SCALE) ||
        !std::isfinite(candidate.REAR_MOTOR_STATIC_FRICTION_TORQUE)) {
      throw std::invalid_argument("Invalid MPC_ROLL_DECOUPLED model/reference/drive configuration; retained previous configuration");
    }
  }
  if (candidate.TILT_FULL_CTRL_MODE == "ROLL_MPC")
    make_online_roll_model(candidate);  // Validate before committing a reload.
  *this = std::move(candidate);
  RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Parameter configuration committed: %s", file_path.c_str());
}

void ControlConfig::load_from_file_impl(const std::string& file_path)
{
  RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Attempting to load parameter file: %s", file_path.c_str());

  // 检查文件是否存在
  if (!std::filesystem::exists(file_path)) {
    throw std::runtime_error("Parameter file does not exist: " + file_path);
  }

  try {
    YAML::Node config = YAML::LoadFile(file_path);
    if (!config.IsMap() || config.size() == 0) {
      throw std::invalid_argument("Parameter YAML must be a nonempty mapping");
    }
    roll_heading_control_enabled = false;  // Older YAMLs use fixed roll reference.
    if (const auto block = config["ROLL_MPC"]) {
      if (!block.IsMap()) throw std::invalid_argument("ROLL_MPC must be a mapping");
      for (const auto& item : block) {
        const auto key = item.first.as<std::string>();
        if (key == "ALGORITHM") roll_mpc_algorithm = item.second.as<std::string>();
        else if (key == "HEADING_CONTROL_ENABLED") roll_heading_control_enabled = item.second.as<bool>();
        else if (key == "Q_THETA") roll_q_theta = item.second.as<double>();
        else if (key == "Q_P") roll_q_p = item.second.as<double>();
        else if (key == "R") roll_r = item.second.as<double>();
        else if (key == "ESO_BANDWIDTH") roll_eso_bandwidth = item.second.as<double>();
        else if (key == "TCN_CORRECTION_LIMIT") roll_tcn_correction_limit = item.second.as<double>();
        else if (key == "TCN_CORRECTION_RATE") roll_tcn_correction_rate = item.second.as<double>();
        else throw std::invalid_argument("Unknown ROLL_MPC parameter: " + key);
      }
    }
    const bool decoupled_requested = config["TILT_FULL_CTRL_MODE"] ?
        config["TILT_FULL_CTRL_MODE"].as<std::string>() == "MPC_ROLL_DECOUPLED" :
        TILT_FULL_CTRL_MODE == "MPC_ROLL_DECOUPLED";
    // Parse the entire new block before changing any configuration fields.
    if (const auto block = config["MPC_ROLL_DECOUPLED"]) {
      if (!block.IsMap()) throw std::invalid_argument("MPC_ROLL_DECOUPLED must be a mapping");
      for (const auto& entry : block) {
        const auto key = entry.first.as<std::string>();
        if (key != "N" && key != "M" && key != "Q_THETA" && key != "Q_P" &&
            key != "R" && key != "LPF_ALPHA") {
          throw std::invalid_argument("Unknown MPC_ROLL_DECOUPLED parameter: " + key);
        }
      }
      auto candidate = MPC_ROLL_DECOUPLED;
      if (block["N"]) candidate.horizon = block["N"].as<int>();
      if (block["M"]) candidate.control_horizon = block["M"].as<int>();
      if (block["Q_THETA"]) candidate.q_theta = block["Q_THETA"].as<double>();
      if (block["Q_P"]) candidate.q_p = block["Q_P"].as<double>();
      if (block["R"]) candidate.r = block["R"].as<double>();
      if (block["LPF_ALPHA"]) candidate.lpf_alpha = block["LPF_ALPHA"].as<double>();
      if (!decoupled_mpc::valid_settings(candidate)) {
        throw std::invalid_argument("Invalid MPC_ROLL_DECOUPLED block; configuration retained");
      }
      MPC_ROLL_DECOUPLED = candidate;
    }
    RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Successfully loaded YAML file: %s", file_path.c_str());

    // 通用参数 - 只有当YAML中存在参数时才更新，不使用默认值
    if (config["ALPHA_D"]) {
        ALPHA_D = config["ALPHA_D"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded ALPHA_D: %f", ALPHA_D);
    }
    if (config["MAX_STEER"]) {
      if (decoupled_requested) {
        // New mode requires numeric radians, not the legacy 90-degree fallback.
        MAX_STEER = config["MAX_STEER"].as<double>();
      } else {
        // 尝试处理可能的表达式
        try {
            if (config["MAX_STEER"].IsScalar()) {
                std::string value_str = config["MAX_STEER"].as<std::string>();
                // 简单检查是否包含表达式
                if (value_str.find("*") != std::string::npos ||
                    value_str.find("/") != std::string::npos ||
                    value_str.find("M_PI") != std::string::npos ||
                    value_str.find("3.14") != std::string::npos) {
                    // 如果是表达式，尝试使用数值
                    MAX_STEER = 1.570796; // 90度的弧度值
                } else {
                    MAX_STEER = config["MAX_STEER"].as<double>();
                }
            } else {
                MAX_STEER = config["MAX_STEER"].as<double>();
            }
        } catch (...) {
            // 如果转换失败，保持默认值
            RCLCPP_WARN(rclcpp::get_logger("BalanceController"), "Failed to parse MAX_STEER, keeping default value");
        }
      }
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded MAX_STEER: %f", MAX_STEER);
    }
    if (config["WHEEL_RADIUS"]) {
        WHEEL_RADIUS = config["WHEEL_RADIUS"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded WHEEL_RADIUS: %f", WHEEL_RADIUS);
    }
    if (config["DRIVE_GEAR_RATIO"]) {
        DRIVE_GEAR_RATIO = config["DRIVE_GEAR_RATIO"].as<double>();
    }
    if (config["DRIVE_RPM_SIGN"]) {
        DRIVE_RPM_SIGN = config["DRIVE_RPM_SIGN"].as<double>() < 0.0 ? -1.0 : 1.0;
    }
    if (config["MOTOR_RPM_DEADBAND"]) {
        MOTOR_RPM_DEADBAND = std::max(0.0, config["MOTOR_RPM_DEADBAND"].as<double>());
    }
    if (config["MOTOR_SPEED_FILTER_TAU"]) {
        MOTOR_SPEED_FILTER_TAU = std::max(0.0, config["MOTOR_SPEED_FILTER_TAU"].as<double>());
    }
    if (config["RELATIVE_POSITION_LIMIT"]) {
        RELATIVE_POSITION_LIMIT = std::max(0.0, config["RELATIVE_POSITION_LIMIT"].as<double>());
    }
    if (config["VELOCITY_ESTIMATE_LIMIT"]) {
        VELOCITY_ESTIMATE_LIMIT = std::max(0.0, config["VELOCITY_ESTIMATE_LIMIT"].as<double>());
    }
    if (config["MOTOR_DATA_TIMEOUT"]) {
        MOTOR_DATA_TIMEOUT = std::max(0.0, config["MOTOR_DATA_TIMEOUT"].as<double>());
    }
    if (config["STATIONARY_RPM_THRESHOLD"]) {
        STATIONARY_RPM_THRESHOLD = std::max(0.0, config["STATIONARY_RPM_THRESHOLD"].as<double>());
    }
    if (config["STATIONARY_GYRO_THRESHOLD"]) {
        STATIONARY_GYRO_THRESHOLD = std::max(0.0, config["STATIONARY_GYRO_THRESHOLD"].as<double>());
    }
    if (config["STATIONARY_ACCEL_THRESHOLD"]) {
        STATIONARY_ACCEL_THRESHOLD = std::max(0.0, config["STATIONARY_ACCEL_THRESHOLD"].as<double>());
    }
    if (config["STATIONARY_CONFIRM_TIME"]) {
        STATIONARY_CONFIRM_TIME = std::max(0.0, config["STATIONARY_CONFIRM_TIME"].as<double>());
    }
    if (config["POSITION_DEADBAND"]) {
        POSITION_DEADBAND = std::max(0.0, config["POSITION_DEADBAND"].as<double>());
    }
    if (config["SPEED_DEADBAND"]) {
        SPEED_DEADBAND = std::max(0.0, config["SPEED_DEADBAND"].as<double>());
    }
    if (config["PI_INTEGRAL_LEAK"]) {
        PI_INTEGRAL_LEAK = std::clamp(config["PI_INTEGRAL_LEAK"].as<double>(), 0.0, 1.0);
    }
  if (config["MAX_TORQUE"]) {
        MAX_TORQUE = config["MAX_TORQUE"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded MAX_TORQUE: %f", MAX_TORQUE);
    }
    if (config["REAR_MOTOR_ENABLED"]) {
        REAR_MOTOR_ENABLED = config["REAR_MOTOR_ENABLED"].as<bool>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded REAR_MOTOR_ENABLED: %d", REAR_MOTOR_ENABLED);
    }
    if (config["REAR_MOTOR_TORQUE_SCALE"]) {
        REAR_MOTOR_TORQUE_SCALE = config["REAR_MOTOR_TORQUE_SCALE"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded REAR_MOTOR_TORQUE_SCALE: %f", REAR_MOTOR_TORQUE_SCALE);
    }
    if (config["REAR_MOTOR_STATIC_FRICTION_TORQUE"]) {
        REAR_MOTOR_STATIC_FRICTION_TORQUE = std::abs(config["REAR_MOTOR_STATIC_FRICTION_TORQUE"].as<double>());
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded REAR_MOTOR_STATIC_FRICTION_TORQUE: %f", REAR_MOTOR_STATIC_FRICTION_TORQUE);
    }
    if (config["EXPERIMENT_SAFETY_ENABLED"]) {
        EXPERIMENT_SAFETY_ENABLED = config["EXPERIMENT_SAFETY_ENABLED"].as<bool>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded EXPERIMENT_SAFETY_ENABLED: %d", EXPERIMENT_SAFETY_ENABLED);
    }
    if (config["SAFETY_MAX_ROLL_DEG"]) {
        SAFETY_MAX_ROLL_DEG = config["SAFETY_MAX_ROLL_DEG"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded SAFETY_MAX_ROLL_DEG: %f", SAFETY_MAX_ROLL_DEG);
    }
    if (config["SAFETY_MAX_SPEED_MPS"]) {
        SAFETY_MAX_SPEED_MPS = config["SAFETY_MAX_SPEED_MPS"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded SAFETY_MAX_SPEED_MPS: %f", SAFETY_MAX_SPEED_MPS);
    }
    if (config["DRIVE_MOTOR_CONTROL_MODE"]) {
        DRIVE_MOTOR_CONTROL_MODE = config["DRIVE_MOTOR_CONTROL_MODE"].as<std::string>();
        std::transform(DRIVE_MOTOR_CONTROL_MODE.begin(), DRIVE_MOTOR_CONTROL_MODE.end(),
                       DRIVE_MOTOR_CONTROL_MODE.begin(),
                       [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        if (DRIVE_MOTOR_CONTROL_MODE != "front_only" &&
            DRIVE_MOTOR_CONTROL_MODE != "rear_only" &&
            DRIVE_MOTOR_CONTROL_MODE != "both") {
            RCLCPP_WARN(rclcpp::get_logger("BalanceController"),
                        "Invalid DRIVE_MOTOR_CONTROL_MODE: %s, fallback to both",
                        DRIVE_MOTOR_CONTROL_MODE.c_str());
            DRIVE_MOTOR_CONTROL_MODE = "both";
        }
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded DRIVE_MOTOR_CONTROL_MODE: %s", DRIVE_MOTOR_CONTROL_MODE.c_str());
    }
    if (config["CAN3_SENSOR_MODE"] || config["CAN5_SENSOR_MODE"]) {
        CAN3_SENSOR_MODE = config["CAN3_SENSOR_MODE"]
                               ? config["CAN3_SENSOR_MODE"].as<std::string>()
                               : config["CAN5_SENSOR_MODE"].as<std::string>();
        std::transform(CAN3_SENSOR_MODE.begin(), CAN3_SENSOR_MODE.end(),
                       CAN3_SENSOR_MODE.begin(),
                       [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        if (CAN3_SENSOR_MODE != "imu" && CAN3_SENSOR_MODE != "ins") {
            RCLCPP_WARN(rclcpp::get_logger("BalanceController"),
                        "Invalid CAN3_SENSOR_MODE: %s, fallback to imu",
                        CAN3_SENSOR_MODE.c_str());
            CAN3_SENSOR_MODE = "imu";
        }
        VEHICLE_STATE_SOURCE = CAN3_SENSOR_MODE;
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"),
                    "Loaded CAN3_SENSOR_MODE: %s", CAN3_SENSOR_MODE.c_str());
    }

    // 目标值
    if (config["TARGET_THETA"]) {
        TARGET_THETA = config["TARGET_THETA"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded TARGET_THETA: %f", TARGET_THETA);
    }
    if (config["TARGET_PHI"]) {
        TARGET_PHI = config["TARGET_PHI"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded TARGET_PHI: %f", TARGET_PHI);
    }
    if (config["PHI_REFERENCE_MODE"]) {
        PHI_REFERENCE_MODE = config["PHI_REFERENCE_MODE"].as<std::string>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded PHI_REFERENCE_MODE: %s", PHI_REFERENCE_MODE.c_str());
    }
    if (!config["CAN3_SENSOR_MODE"] && !config["CAN5_SENSOR_MODE"] &&
        config["VEHICLE_STATE_SOURCE"]) {
        VEHICLE_STATE_SOURCE = config["VEHICLE_STATE_SOURCE"].as<std::string>();
        CAN3_SENSOR_MODE = VEHICLE_STATE_SOURCE;
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded VEHICLE_STATE_SOURCE: %s", VEHICLE_STATE_SOURCE.c_str());
    }
    if (config["TARGET_SPEED"]) {
        TARGET_SPEED = config["TARGET_SPEED"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded TARGET_SPEED: %f", TARGET_SPEED);
    }
    if (config["CREEP_THETA_REFERENCE_MODE"]) {
        CREEP_THETA_REFERENCE_MODE = config["CREEP_THETA_REFERENCE_MODE"].as<std::string>();
        std::transform(CREEP_THETA_REFERENCE_MODE.begin(), CREEP_THETA_REFERENCE_MODE.end(),
                       CREEP_THETA_REFERENCE_MODE.begin(),
                       [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
        if (CREEP_THETA_REFERENCE_MODE != "FIXED" &&
            CREEP_THETA_REFERENCE_MODE != "ADAPTIVE_PI") {
            RCLCPP_WARN(rclcpp::get_logger("BalanceController"),
                        "Invalid CREEP_THETA_REFERENCE_MODE: %s, fallback to FIXED",
                        CREEP_THETA_REFERENCE_MODE.c_str());
            CREEP_THETA_REFERENCE_MODE = "FIXED";
        }
    }
    if (config["CREEP_POSITION_REFERENCE"]) {
        CREEP_POSITION_REFERENCE = config["CREEP_POSITION_REFERENCE"].as<double>();
    }
    if (config["CREEP_THETA_FIXED"]) {
        CREEP_THETA_FIXED = config["CREEP_THETA_FIXED"].as<double>();
    }
    if (config["CREEP_THETA_RATE_MAX"]) {
        CREEP_THETA_RATE_MAX = std::max(0.0, config["CREEP_THETA_RATE_MAX"].as<double>());
    }
    if (config["CREEP_TD_WN"]) {
        CREEP_TD_WN = std::max(0.0, config["CREEP_TD_WN"].as<double>());
    }
    if (config["CREEP_K_X"]) {
        CREEP_K_X = config["CREEP_K_X"].as<double>();
    }
    if (config["CREEP_U_REF_MAX"]) {
        CREEP_U_REF_MAX = std::max(0.0, config["CREEP_U_REF_MAX"].as<double>());
    }
    if (config["CREEP_KP_THETA"]) {
        CREEP_KP_THETA = config["CREEP_KP_THETA"].as<double>();
    }
    if (config["CREEP_KI_THETA"]) {
        CREEP_KI_THETA = config["CREEP_KI_THETA"].as<double>();
    }
    if (config["CREEP_THETA_OFFSET_MAX"]) {
        CREEP_THETA_OFFSET_MAX = std::max(0.0, config["CREEP_THETA_OFFSET_MAX"].as<double>());
    }
    if (config["CREEP_PI_INTEGRAL_MAX"]) {
        CREEP_PI_INTEGRAL_MAX = std::max(0.0, config["CREEP_PI_INTEGRAL_MAX"].as<double>());
    }

    // 意图识别参数：支持顶层 INTENT_*，也支持仿真配置中的 intent_recognition 节点
    YAML::Node intent_config = config["intent_recognition"];
    auto load_intent_bool = [&](const char* flat_key, const char* nested_key,
                                bool& target) {
        if (config[flat_key]) {
            target = config[flat_key].as<bool>();
        } else if (intent_config && intent_config[nested_key]) {
            target = intent_config[nested_key].as<bool>();
        }
    };
    auto load_intent_int = [&](const char* flat_key, const char* nested_key,
                               int& target) {
        if (config[flat_key]) {
            target = config[flat_key].as<int>();
        } else if (intent_config && intent_config[nested_key]) {
            target = intent_config[nested_key].as<int>();
        }
    };
    auto load_intent_double = [&](const char* flat_key, const char* nested_key,
                                  double& target) {
        if (config[flat_key]) {
            target = config[flat_key].as<double>();
        } else if (intent_config && intent_config[nested_key]) {
            target = intent_config[nested_key].as<double>();
        }
    };
    auto load_intent_string = [&](const char* flat_key, const char* nested_key,
                                  std::string& target) {
        if (config[flat_key]) {
            target = config[flat_key].as<std::string>();
        } else if (intent_config && intent_config[nested_key]) {
            target = intent_config[nested_key].as<std::string>();
        }
    };

    load_intent_bool("INTENT_RECOGNITION_ENABLED", "enabled", INTENT_RECOGNITION_ENABLED);
    load_intent_bool("INTENT_CONTROL_ENABLED", "control_enabled", INTENT_CONTROL_ENABLED);
    load_intent_int("INTENT_WINDOW_SIZE", "window_size", INTENT_WINDOW_SIZE);
    load_intent_double("INTENT_MAX_DT", "max_dt", INTENT_MAX_DT);
    load_intent_double("INTENT_LAMBDA", "intent_lambda", INTENT_LAMBDA);
    load_intent_double("INTENT_U_REF", "u_ref", INTENT_U_REF);
    load_intent_double("INTENT_THETA_REF_DEG", "theta_ref_deg", INTENT_THETA_REF_DEG);
    load_intent_double("INTENT_DELTA_THETA_REF_DEG", "delta_theta_ref_deg", INTENT_DELTA_THETA_REF_DEG);
    load_intent_double("INTENT_P_REF_DEG_S", "p_ref_deg_s", INTENT_P_REF_DEG_S);
    load_intent_double("INTENT_DELTA_DOT_REF_DEG_S", "delta_dot_ref_deg_s", INTENT_DELTA_DOT_REF_DEG_S);
    load_intent_double("INTENT_ROLL_INT_REF_DEG_S", "roll_int_ref_deg_s", INTENT_ROLL_INT_REF_DEG_S);
    load_intent_double("INTENT_K_THETA", "k_theta", INTENT_K_THETA);
    load_intent_double("INTENT_K_DELTA_THETA", "k_delta_theta", INTENT_K_DELTA_THETA);
    load_intent_double("INTENT_K_P", "k_p", INTENT_K_P);
    load_intent_double("INTENT_K_DELTA_DOT", "k_delta_dot", INTENT_K_DELTA_DOT);
    load_intent_double("INTENT_K_F", "k_f", INTENT_K_F);
    load_intent_bool("INTENT_PUBLISH_ZERO_FOR_NATURAL", "publish_zero_for_natural", INTENT_PUBLISH_ZERO_FOR_NATURAL);
    load_intent_bool("INTENT_FILTER_ENABLED", "filter_enabled", INTENT_FILTER_ENABLED);
    load_intent_double("INTENT_ROLL_FILTER_TAU_SEC", "roll_filter_tau_sec", INTENT_ROLL_FILTER_TAU_SEC);
    load_intent_double("INTENT_RATE_FILTER_TAU_SEC", "rate_filter_tau_sec", INTENT_RATE_FILTER_TAU_SEC);
    load_intent_double("INTENT_DELTA_DOT_FILTER_TAU_SEC", "delta_dot_filter_tau_sec", INTENT_DELTA_DOT_FILTER_TAU_SEC);
    load_intent_double("INTENT_HISTORY_SEC", "history_sec", INTENT_HISTORY_SEC);
    load_intent_double("INTENT_GUARD_SEC", "guard_sec", INTENT_GUARD_SEC);
    load_intent_double("INTENT_WINDOW_SEC", "intent_window_sec", INTENT_WINDOW_SEC);
    load_intent_double("INTENT_ONSET_THRESHOLD_DEG", "onset_threshold_deg", INTENT_ONSET_THRESHOLD_DEG);
    load_intent_double("INTENT_PEAK_THRESHOLD_DEG", "peak_threshold_deg", INTENT_PEAK_THRESHOLD_DEG);
    load_intent_double("INTENT_RATE_THRESHOLD_DEG_S", "rate_threshold_deg_s", INTENT_RATE_THRESHOLD_DEG_S);
    load_intent_double("INTENT_MIN_DURATION_SEC", "min_duration_sec", INTENT_MIN_DURATION_SEC);
    load_intent_double("INTENT_CLASSIFIER_THRESHOLD", "classifier_threshold", INTENT_CLASSIFIER_THRESHOLD);
    load_intent_double("INTENT_LARGE_ROLL_THRESHOLD_DEG", "large_roll_threshold_deg", INTENT_LARGE_ROLL_THRESHOLD_DEG);
    load_intent_double("INTENT_LARGE_ROLL_RATE_THRESHOLD_DEG_S", "large_roll_rate_threshold_deg_s", INTENT_LARGE_ROLL_RATE_THRESHOLD_DEG_S);
    load_intent_double("INTENT_LARGE_ROLL_SIGN_CONSISTENCY", "large_roll_sign_consistency", INTENT_LARGE_ROLL_SIGN_CONSISTENCY);
    load_intent_double("INTENT_LARGE_ROLL_SCORE_FLOOR", "large_roll_score_floor", INTENT_LARGE_ROLL_SCORE_FLOOR);
    load_intent_double("INTENT_MIN_HISTORY_READY_SEC", "min_history_ready_sec", INTENT_MIN_HISTORY_READY_SEC);
    load_intent_double("INTENT_MIN_BASELINE_COVERAGE", "min_baseline_coverage", INTENT_MIN_BASELINE_COVERAGE);
    load_intent_double("INTENT_HOLD_TIME_REF_SEC", "hold_time_ref_sec", INTENT_HOLD_TIME_REF_SEC);
    load_intent_double("INTENT_SUSTAINED_INTEGRAL_REF_DEG_S", "sustained_integral_ref_deg_s", INTENT_SUSTAINED_INTEGRAL_REF_DEG_S);
    load_intent_double("INTENT_SIGN_DEADBAND_DEG", "sign_deadband_deg", INTENT_SIGN_DEADBAND_DEG);
    load_intent_double("INTENT_DURATION_WEIGHT", "duration_weight", INTENT_DURATION_WEIGHT);
    load_intent_double("INTENT_SAME_SIDE_WEIGHT", "same_side_weight", INTENT_SAME_SIDE_WEIGHT);
    load_intent_double("INTENT_INTEGRAL_WEIGHT", "integral_weight", INTENT_INTEGRAL_WEIGHT);
    load_intent_double("INTENT_STABILITY_WEIGHT", "stability_weight", INTENT_STABILITY_WEIGHT);
    load_intent_double("INTENT_RATE_WEIGHT", "rate_weight", INTENT_RATE_WEIGHT);
    load_intent_double("INTENT_ROLL_WEIGHT", "roll_weight", INTENT_ROLL_WEIGHT);
    load_intent_double("INTENT_SHAKE_PENALTY_WEIGHT", "shake_penalty_weight", INTENT_SHAKE_PENALTY_WEIGHT);
    load_intent_double("INTENT_SHOCK_PENALTY_WEIGHT", "shock_penalty_weight", INTENT_SHOCK_PENALTY_WEIGHT);
    load_intent_bool("INTENT_TARGET_HEADING_ENABLED", "target_heading_enabled", INTENT_TARGET_HEADING_ENABLED);
    load_intent_double("INTENT_TARGET_HEADING_GAIN_DEG_S", "target_heading_gain_deg_s", INTENT_TARGET_HEADING_GAIN_DEG_S);
    load_intent_double("INTENT_TARGET_HEADING_INTEGRAL_GAIN_DEG_S", "target_heading_integral_gain_deg_s", INTENT_TARGET_HEADING_INTEGRAL_GAIN_DEG_S);
    load_intent_double("INTENT_TARGET_HEADING_MAX_RATE_DEG_S", "target_heading_max_rate_deg_s", INTENT_TARGET_HEADING_MAX_RATE_DEG_S);
    load_intent_double("INTENT_TARGET_HEADING_DEADBAND", "target_heading_deadband", INTENT_TARGET_HEADING_DEADBAND);
    load_intent_double("INTENT_TARGET_HEADING_INTEGRAL_TRIGGER", "target_heading_integral_trigger", INTENT_TARGET_HEADING_INTEGRAL_TRIGGER);
    load_intent_double("TARGET_HEADING_TIMEOUT_SEC", "target_heading_timeout_sec", TARGET_HEADING_TIMEOUT_SEC);
    load_intent_string("INTENT_VALUE_TOPIC", "intent_topic", INTENT_VALUE_TOPIC);
    load_intent_string("INTENT_UNFILTERED_VALUE_TOPIC", "unfiltered_intent_topic", INTENT_UNFILTERED_VALUE_TOPIC);
    load_intent_string("INTENT_INTEGRAL_TOPIC", "intent_integral_topic", INTENT_INTEGRAL_TOPIC);
    load_intent_string("INTENT_TARGET_HEADING_TOPIC", "target_heading_topic", INTENT_TARGET_HEADING_TOPIC);
    RCLCPP_INFO(rclcpp::get_logger("BalanceController"),
                "Loaded intent recognition: enabled=%s, intent_topic=%s, unfiltered_intent_topic=%s, intent_integral_topic=%s, target_heading_topic=%s",
                INTENT_RECOGNITION_ENABLED ? "true" : "false",
                INTENT_VALUE_TOPIC.c_str(),
                INTENT_UNFILTERED_VALUE_TOPIC.c_str(),
                INTENT_INTEGRAL_TOPIC.c_str(),
                INTENT_TARGET_HEADING_TOPIC.c_str());

    // 动态速度调整参数
    if (config["INITIAL_TARGET_SPEED"]) {
        INITIAL_TARGET_SPEED = config["INITIAL_TARGET_SPEED"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded INITIAL_TARGET_SPEED: %f", INITIAL_TARGET_SPEED);
    }
    if (config["FINAL_TARGET_SPEED"]) {
        FINAL_TARGET_SPEED = config["FINAL_TARGET_SPEED"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded FINAL_TARGET_SPEED: %f", FINAL_TARGET_SPEED);
    }
    if (config["SPEED_CHANGE_START_TIME"]) {
        SPEED_CHANGE_START_TIME = config["SPEED_CHANGE_START_TIME"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded SPEED_CHANGE_START_TIME: %f", SPEED_CHANGE_START_TIME);
    }
    if (config["SPEED_CHANGE_DURATION"]) {
        SPEED_CHANGE_DURATION = config["SPEED_CHANGE_DURATION"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded SPEED_CHANGE_DURATION: %f", SPEED_CHANGE_DURATION);
    }

    // PID参数
    if (config["SPEED_KP"]) {
        SPEED_KP = config["SPEED_KP"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded SPEED_KP: %f", SPEED_KP);
    }
    if (config["SPEED_KI"]) {
        SPEED_KI = config["SPEED_KI"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded SPEED_KI: %f", SPEED_KI);
    }
    if (config["SPEED_KD"]) {
        SPEED_KD = config["SPEED_KD"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded SPEED_KD: %f", SPEED_KD);
    }
    //二阶adrc
    if (config["second_order_ADRC_WO"]) {
        second_order_ADRC_WO = config["second_order_ADRC_WO"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded second_order_ADRC_WO: %f", second_order_ADRC_WO);
    }
    if (config["second_order_ADRC_B0"]) {
        second_order_ADRC_B0 = config["second_order_ADRC_B0"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded second_order_ADRC_B0: %f", second_order_ADRC_B0);
    }
    if (config["second_order_ADRC_WC"]) {
        second_order_ADRC_WC = config["second_order_ADRC_WC"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded second_order_ADRC_WC: %f", second_order_ADRC_WC);
    }

    if (config["second_order_ADRC_WO_creep"]) {
        second_order_ADRC_WO_creep = config["second_order_ADRC_WO_creep"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded second_order_ADRC_WO_creep: %f", second_order_ADRC_WO_creep);
    }
    if (config["second_order_ADRC_B0_creep"]) {
        second_order_ADRC_B0_creep = config["second_order_ADRC_B0_creep"].as<double>();
        second_order_ADRC_B0_creep_f = second_order_ADRC_B0_creep;
        second_order_ADRC_B0_creep_r = second_order_ADRC_B0_creep;
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded second_order_ADRC_B0_creep: %f", second_order_ADRC_B0_creep);
    }
    if (config["second_order_ADRC_B0_creep_f"]) {
        second_order_ADRC_B0_creep_f = config["second_order_ADRC_B0_creep_f"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded second_order_ADRC_B0_creep_f: %f", second_order_ADRC_B0_creep_f);
    }
    if (config["second_order_ADRC_B0_creep_r"]) {
        second_order_ADRC_B0_creep_r = config["second_order_ADRC_B0_creep_r"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded second_order_ADRC_B0_creep_r: %f", second_order_ADRC_B0_creep_r);
    }
    if (config["second_order_ADRC_WC_creep"]) {
        second_order_ADRC_WC_creep = config["second_order_ADRC_WC_creep"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded second_order_ADRC_WC_creep: %f", second_order_ADRC_WC_creep);
    }

    // 物理参数
    if (config["MASS"]) {
        MASS = config["MASS"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded MASS: %f", MASS);
    }
    if (config["GRAVITY"]) {
        GRAVITY = config["GRAVITY"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded GRAVITY: %f", GRAVITY);
    }
    if (config["MODEL_I_XX"]) {
        MODEL_I_XX = config["MODEL_I_XX"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded MODEL_I_XX: %f", MODEL_I_XX);
    }
    if (config["MODEL_I_ZZ"]) {
        MODEL_I_ZZ = config["MODEL_I_ZZ"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded MODEL_I_ZZ: %f", MODEL_I_ZZ);
    }
    if (config["MODEL_H"]) {
        MODEL_H = config["MODEL_H"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded MODEL_H: %f", MODEL_H);
    }
    if (config["MODEL_L_F"]) {
        MODEL_L_F = config["MODEL_L_F"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded MODEL_L_F: %f", MODEL_L_F);
    }
    if (config["MODEL_L_R"]) {
        MODEL_L_R = config["MODEL_L_R"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded MODEL_L_R: %f", MODEL_L_R);
    }
    if (config["MODEL_C_ALPHA_F"]) {
        MODEL_C_ALPHA_F = config["MODEL_C_ALPHA_F"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded MODEL_C_ALPHA_F: %f", MODEL_C_ALPHA_F);
    }

    // LQR权重矩阵 - Theta Integral Control
    if (config["LQR_Q_THETA_INTEGRAL"]) {
        auto arr = config["LQR_Q_THETA_INTEGRAL"].as<std::vector<double>>();
        if (arr.size() >= 16) {
            LQR_Q_THETA_INTEGRAL << arr[0],  arr[1],  arr[2],  arr[3],
                                 arr[4],  arr[5],  arr[6],  arr[7],
                                 arr[8],  arr[9],  arr[10], arr[11],
                                 arr[12], arr[13], arr[14], arr[15];
            RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded LQR_Q_THETA_INTEGRAL matrix");
        }
    }
    if (config["LQR_R_THETA_INTEGRAL"]) {
        auto arr = config["LQR_R_THETA_INTEGRAL"].as<std::vector<double>>();
        if (arr.size() >= 4) {
            LQR_R_THETA_INTEGRAL << arr[0], arr[1],
                                  arr[2], arr[3];
            RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded LQR_R_THETA_INTEGRAL matrix");
        }
    }
    // LQR权重矩阵 - Theta-Phi Light Control
    if (config["LQR_Q_THETA_PHI_LIGHT"]) {
        auto arr = config["LQR_Q_THETA_PHI_LIGHT"].as<std::vector<double>>();
        if (arr.size() >= 16) {
            LQR_Q_THETA_PHI_LIGHT << arr[0],  arr[1],  arr[2],  arr[3],
                                    arr[4],  arr[5],  arr[6],  arr[7],
                                    arr[8],  arr[9],  arr[10], arr[11],
                                    arr[12], arr[13], arr[14], arr[15];

            RCLCPP_INFO(
                rclcpp::get_logger("BalanceController"),
                "Loaded LQR_Q_THETA_PHI_LIGHT matrix");
        }
    }

    if (config["LQR_R_THETA_PHI_LIGHT"]) {
        auto arr = config["LQR_R_THETA_PHI_LIGHT"].as<std::vector<double>>();
        if (arr.size() >= 1) {
            LQR_R_THETA_PHI_LIGHT(0,0) = arr[0];

            RCLCPP_INFO(
                rclcpp::get_logger("BalanceController"),
                "Loaded LQR_R_THETA_PHI_LIGHT matrix");
        }
    }
    // MPC参数 - Theta Integral Control
    if (config["MPC_PREDICTION_HORIZON"]) {
        MPC_PREDICTION_HORIZON = config["MPC_PREDICTION_HORIZON"].as<int>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded MPC_PREDICTION_HORIZON: %d", MPC_PREDICTION_HORIZON);
    }
    if (config["MPC_CONTROL_HORIZON"]) {
        MPC_CONTROL_HORIZON = config["MPC_CONTROL_HORIZON"].as<int>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded MPC_CONTROL_HORIZON: %d", MPC_CONTROL_HORIZON);
    }
    if (config["MPC_Q_THETA_INTEGRAL"]) {
        auto arr = config["MPC_Q_THETA_INTEGRAL"].as<std::vector<double>>();
        if (arr.size() >= 16) {
            MPC_Q_THETA_INTEGRAL << arr[0],  arr[1],  arr[2],  arr[3],
                                 arr[4],  arr[5],  arr[6],  arr[7],
                                 arr[8],  arr[9],  arr[10], arr[11],
                                 arr[12], arr[13], arr[14], arr[15];
            RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded MPC_Q_THETA_INTEGRAL matrix");
        }
    }
    if (config["MPC_R_THETA_INTEGRAL"]) {
        auto arr = config["MPC_R_THETA_INTEGRAL"].as<std::vector<double>>();
        if (arr.size() >= 4) {
            MPC_R_THETA_INTEGRAL << arr[0], arr[1],
                                  arr[2], arr[3];
            RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded MPC_R_THETA_INTEGRAL matrix");
        }
    }
    if (config["MPC_RD_THETA_INTEGRAL"]) {
        auto arr = config["MPC_RD_THETA_INTEGRAL"].as<std::vector<double>>();
        if (arr.size() >= 4) {
            MPC_RD_THETA_INTEGRAL << arr[0], arr[1],
                                   arr[2], arr[3];
            RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded MPC_RD_THETA_INTEGRAL matrix");
        }
    }
    if (config["DELTA_LPF_ALPHA"]) {
        DELTA_LPF_ALPHA = config["DELTA_LPF_ALPHA"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded DELTA_LPF_ALPHA: %f", DELTA_LPF_ALPHA);
    }
    if (config["STEERING_COMMAND_DELAY_ENABLED"]) {
        STEERING_COMMAND_DELAY_ENABLED = config["STEERING_COMMAND_DELAY_ENABLED"].as<bool>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded STEERING_COMMAND_DELAY_ENABLED: %s",
                    STEERING_COMMAND_DELAY_ENABLED ? "true" : "false");
    }
    if (config["STEERING_COMMAND_DELAY_SEC"]) {
        STEERING_COMMAND_DELAY_SEC = std::max(0.0, config["STEERING_COMMAND_DELAY_SEC"].as<double>());
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded STEERING_COMMAND_DELAY_SEC: %f",
                    STEERING_COMMAND_DELAY_SEC);
    }
    if (config["STEERING_COMMAND_FIRST_ORDER_ENABLED"]) {
        STEERING_COMMAND_FIRST_ORDER_ENABLED = config["STEERING_COMMAND_FIRST_ORDER_ENABLED"].as<bool>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded STEERING_COMMAND_FIRST_ORDER_ENABLED: %s",
                    STEERING_COMMAND_FIRST_ORDER_ENABLED ? "true" : "false");
    }
    if (config["STEERING_COMMAND_FIRST_ORDER_TAU_SEC"]) {
        STEERING_COMMAND_FIRST_ORDER_TAU_SEC = std::max(0.0, config["STEERING_COMMAND_FIRST_ORDER_TAU_SEC"].as<double>());
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded STEERING_COMMAND_FIRST_ORDER_TAU_SEC: %f",
                    STEERING_COMMAND_FIRST_ORDER_TAU_SEC);
    }
    if (config["MPC_MAX_F_XF"]) {
        MPC_MAX_F_XF = config["MPC_MAX_F_XF"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded MPC_MAX_F_XF: %f", MPC_MAX_F_XF);
    }
    if (config["MPC_MIN_F_XF"]) {
        MPC_MIN_F_XF = config["MPC_MIN_F_XF"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded MPC_MIN_F_XF: %f", MPC_MIN_F_XF);
    }
    if (config["MPC_MAX_DELTA_F_XF"]) {
        MPC_MAX_DELTA_F_XF = config["MPC_MAX_DELTA_F_XF"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded MPC_MAX_DELTA_F_XF: %f", MPC_MAX_DELTA_F_XF);
    }
    if (config["MPC_MAX_DELTA_STEER"]) {
        MPC_MAX_DELTA_STEER = config["MPC_MAX_DELTA_STEER"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded MPC_MAX_DELTA_STEER: %f", MPC_MAX_DELTA_STEER);
    }

    // LQR权重矩阵 - Single Input F-LQR Creep Control
    if (config["SINGLE_INPUT_F_LQR_Q"]) {
        auto arr = config["SINGLE_INPUT_F_LQR_Q"].as<std::vector<double>>();
        if (arr.size() >= 16) {
            SINGLE_INPUT_F_LQR_Q << arr[0],  arr[1],  arr[2],  arr[3],
                                 arr[4],  arr[5],  arr[6],  arr[7],
                                 arr[8],  arr[9],  arr[10], arr[11],
                                 arr[12], arr[13], arr[14], arr[15];
            RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded SINGLE_INPUT_F_LQR_Q matrix");
        }
    }
    if (config["SINGLE_INPUT_F_LQR_R"]) {
        SINGLE_INPUT_F_LQR_R = config["SINGLE_INPUT_F_LQR_R"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded SINGLE_INPUT_F_LQR_R: %f", SINGLE_INPUT_F_LQR_R);
    }

    // 其他参数 - Single Input F-LQR Creep Control
    if (config["SINGLE_INPUT_F_LQR_DELTA_BIAS"]) {
        SINGLE_INPUT_F_LQR_DELTA_BIAS = config["SINGLE_INPUT_F_LQR_DELTA_BIAS"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded SINGLE_INPUT_F_LQR_DELTA_BIAS: %f", SINGLE_INPUT_F_LQR_DELTA_BIAS);
    }
    if (config["SINGLE_INPUT_F_LQR_SLOW_STEER_KS"]) {
        SINGLE_INPUT_F_LQR_SLOW_STEER_KS = config["SINGLE_INPUT_F_LQR_SLOW_STEER_KS"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded SINGLE_INPUT_F_LQR_SLOW_STEER_KS: %f", SINGLE_INPUT_F_LQR_SLOW_STEER_KS);
    }
    if (config["SINGLE_INPUT_F_LQR_SLOW_STEER_KSP"]) {
        SINGLE_INPUT_F_LQR_SLOW_STEER_KSP = config["SINGLE_INPUT_F_LQR_SLOW_STEER_KSP"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded SINGLE_INPUT_F_LQR_SLOW_STEER_KSP: %f", SINGLE_INPUT_F_LQR_SLOW_STEER_KSP);
    }
    if (config["SINGLE_INPUT_F_LQR_TARGET_SPEED"]) {
        SINGLE_INPUT_F_LQR_TARGET_SPEED = config["SINGLE_INPUT_F_LQR_TARGET_SPEED"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded SINGLE_INPUT_F_LQR_TARGET_SPEED: %f", SINGLE_INPUT_F_LQR_TARGET_SPEED);
    }
    if (config["SINGLE_INPUT_F_LQR_DRAG_COEFF"]) {
        SINGLE_INPUT_F_LQR_DRAG_COEFF = config["SINGLE_INPUT_F_LQR_DRAG_COEFF"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded SINGLE_INPUT_F_LQR_DRAG_COEFF: %f", SINGLE_INPUT_F_LQR_DRAG_COEFF);
    }
    if (config["SINGLE_INPUT_F_LQR_REVERSE_FORCE_SCALE"]) {
        SINGLE_INPUT_F_LQR_REVERSE_FORCE_SCALE = std::max(0.0, config["SINGLE_INPUT_F_LQR_REVERSE_FORCE_SCALE"].as<double>());
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded SINGLE_INPUT_F_LQR_REVERSE_FORCE_SCALE: %f", SINGLE_INPUT_F_LQR_REVERSE_FORCE_SCALE);
    }
    if (config["CENTRIFUGAL_COMPENSATION_ENABLED"]) {
        CENTRIFUGAL_COMPENSATION_ENABLED = config["CENTRIFUGAL_COMPENSATION_ENABLED"].as<bool>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"),
                    "Loaded CENTRIFUGAL_COMPENSATION_ENABLED: %d",
                    CENTRIFUGAL_COMPENSATION_ENABLED);
    }
    if (config["CENTRIFUGAL_COMPENSATION_GAIN"]) {
        CENTRIFUGAL_COMPENSATION_GAIN = config["CENTRIFUGAL_COMPENSATION_GAIN"].as<double>();
    }
    if (config["CENTRIFUGAL_COMPENSATION_MIN_SPEED_MPS"]) {
        CENTRIFUGAL_COMPENSATION_MIN_SPEED_MPS = std::max(
            0.0, config["CENTRIFUGAL_COMPENSATION_MIN_SPEED_MPS"].as<double>());
    }
    if (config["CENTRIFUGAL_COMPENSATION_MAX_ROLL_DEG"]) {
        CENTRIFUGAL_COMPENSATION_MAX_ROLL_DEG = std::max(
            0.0, config["CENTRIFUGAL_COMPENSATION_MAX_ROLL_DEG"].as<double>());
    }
    if (config["CENTRIFUGAL_COMPENSATION_FILTER_TAU_SEC"]) {
        CENTRIFUGAL_COMPENSATION_FILTER_TAU_SEC = std::max(
            0.0, config["CENTRIFUGAL_COMPENSATION_FILTER_TAU_SEC"].as<double>());
    }
    if (config["CENTRIFUGAL_COMPENSATION_SIGN"]) {
        const double sign = config["CENTRIFUGAL_COMPENSATION_SIGN"].as<double>();
        CENTRIFUGAL_COMPENSATION_SIGN = sign < 0.0 ? -1.0 : 1.0;
    }
    if (config["target_theta_now_data"]) {
        target_theta_now_data = config["target_theta_now_data"].as<double>();
        if (!config["CREEP_THETA_FIXED"]) {
            CREEP_THETA_FIXED = target_theta_now_data;
        }
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded target_theta_now_data: %f", target_theta_now_data);
    }

    // MPC参数 - Single Input Control
    if (config["MPC_PREDICTION_HORIZON_input"]) {
        MPC_PREDICTION_HORIZON_input = config["MPC_PREDICTION_HORIZON_input"].as<int>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded MPC_PREDICTION_HORIZON_input: %d", MPC_PREDICTION_HORIZON_input);
    }
    if (config["MPC_CONTROL_HORIZON_input"]) {
        MPC_CONTROL_HORIZON_input = config["MPC_CONTROL_HORIZON_input"].as<int>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded MPC_CONTROL_HORIZON_input: %d", MPC_CONTROL_HORIZON_input);
    }
    if (config["MPC_Q_SINGLE_INPUT"]) {
        auto arr = config["MPC_Q_SINGLE_INPUT"].as<std::vector<double>>();
        if (arr.size() >= 16) {
            MPC_Q_SINGLE_INPUT << arr[0],  arr[1],  arr[2],  arr[3],
                                 arr[4],  arr[5],  arr[6],  arr[7],
                                 arr[8],  arr[9],  arr[10], arr[11],
                                 arr[12], arr[13], arr[14], arr[15];
            RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded MPC_Q_SINGLE_INPUT matrix");
        }
    }
    if (config["SINGLE_INPUT_F_MPC_R"]) {
        SINGLE_INPUT_F_MPC_R = config["SINGLE_INPUT_F_MPC_R"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded SINGLE_INPUT_F_MPC_R: %f", SINGLE_INPUT_F_MPC_R);
    }
    if (config["SINGLE_INPUT_F_MPC_Rd"]) {
        SINGLE_INPUT_F_MPC_Rd = config["SINGLE_INPUT_F_MPC_Rd"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded SINGLE_INPUT_F_MPC_Rd: %f", SINGLE_INPUT_F_MPC_Rd);
    }

    // 积分死区参数
    if (config["THETA_INTEGRAL_DEADZONE"]) {
        THETA_INTEGRAL_DEADZONE = config["THETA_INTEGRAL_DEADZONE"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded THETA_INTEGRAL_DEADZONE: %f", THETA_INTEGRAL_DEADZONE);
    }

    // 控制模式选择
    if (config["TILT_FULL_CTRL_MODE"]) {
        TILT_FULL_CTRL_MODE = config["TILT_FULL_CTRL_MODE"].as<std::string>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded TILT_FULL_CTRL_MODE: %s", TILT_FULL_CTRL_MODE.c_str());
    }
    if (config["TILT_S_ADRC_B0"]) {
        TILT_S_ADRC_B0 = config["TILT_S_ADRC_B0"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded TILT_S_ADRC_B0: %f", TILT_S_ADRC_B0);
    }
    if (config["TILT_S_ADRC_WC"]) {
        TILT_S_ADRC_WC = config["TILT_S_ADRC_WC"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded TILT_S_ADRC_WC: %f", TILT_S_ADRC_WC);
    }
    if (config["TILT_S_ADRC_WO"]) {
        TILT_S_ADRC_WO = config["TILT_S_ADRC_WO"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded TILT_S_ADRC_WO: %f", TILT_S_ADRC_WO);
    }
    if (config["target_theta_now_data"]) {
        target_theta_now_data = config["target_theta_now_data"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded target_theta_now_data: %f", target_theta_now_data);
    }
    if (config["test_mode_step_time"]) {
        test_mode_step_time = config["test_mode_step_time"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded test_mode_step_time: %f", test_mode_step_time);
    }
    if (config["test_mode_step_amplitude"]) {
        test_mode_step_amplitude = config["test_mode_step_amplitude"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded test_mode_step_amplitude: %f", test_mode_step_amplitude);
    }
    if (config["test_mode_tau"]) {
        test_mode_tau = config["test_mode_tau"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded test_mode_tau: %f", test_mode_tau);
    }
    if (config["test_mode_ADRC_B0"]) {
        test_mode_ADRC_B0 = config["test_mode_ADRC_B0"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded test_mode_ADRC_B0: %f", test_mode_ADRC_B0);
    }
    if (config["test_mode_ADRC_WO"]) {
        test_mode_ADRC_WO = config["test_mode_ADRC_WO"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded test_mode_ADRC_WO: %f", test_mode_ADRC_WO);
    }
    if (config["test_mode_ADRC_WC"]) {
        test_mode_ADRC_WC = config["test_mode_ADRC_WC"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded test_mode_ADRC_WC: %f", test_mode_ADRC_WC);
    }

    // 新增：phi PI控制器参数
    if (config["PHI_PI_KP"]) {
        PHI_PI_KP = config["PHI_PI_KP"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded PHI_PI_KP: %f", PHI_PI_KP);
    }
    if (config["PHI_PI_KI"]) {
        PHI_PI_KI = config["PHI_PI_KI"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded PHI_PI_KI: %f", PHI_PI_KI);
    }
    if (config["MAX_THETA_CORRECTION"]) {
        MAX_THETA_CORRECTION = config["MAX_THETA_CORRECTION"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded MAX_THETA_CORRECTION: %f", MAX_THETA_CORRECTION);
    }

    // ========== MPC-ESO Parameters ==========
    // 基础参数
    if (config["MPC_ESO_ENABLED"]) {
        MPC_ESO_ENABLED = config["MPC_ESO_ENABLED"].as<bool>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded MPC_ESO_ENABLED: %s", MPC_ESO_ENABLED ? "true" : "false");
    }
    if (config["MPC_ESO_WO"]) {
        MPC_ESO_WO = config["MPC_ESO_WO"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded MPC_ESO_WO: %f", MPC_ESO_WO);
    }
    if (config["MPC_ESO_ADAPTIVE_GAIN"]) {
        MPC_ESO_ADAPTIVE_GAIN = config["MPC_ESO_ADAPTIVE_GAIN"].as<bool>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded MPC_ESO_ADAPTIVE_GAIN: %s", MPC_ESO_ADAPTIVE_GAIN ? "true" : "false");
    }
    if (config["MPC_ESO_ADAPTIVE_ERROR_THRESHOLD_P"]) {
        MPC_ESO_ADAPTIVE_ERROR_THRESHOLD_P = config["MPC_ESO_ADAPTIVE_ERROR_THRESHOLD_P"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded MPC_ESO_ADAPTIVE_ERROR_THRESHOLD_P: %f", MPC_ESO_ADAPTIVE_ERROR_THRESHOLD_P);
    }
    if (config["MPC_ESO_ADAPTIVE_ERROR_THRESHOLD_U"]) {
        MPC_ESO_ADAPTIVE_ERROR_THRESHOLD_U = config["MPC_ESO_ADAPTIVE_ERROR_THRESHOLD_U"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded MPC_ESO_ADAPTIVE_ERROR_THRESHOLD_U: %f", MPC_ESO_ADAPTIVE_ERROR_THRESHOLD_U);
    }
    if (config["MPC_ESO_DISTURBANCE_LIMIT_P"]) {
        MPC_ESO_DISTURBANCE_LIMIT_P = config["MPC_ESO_DISTURBANCE_LIMIT_P"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded MPC_ESO_DISTURBANCE_LIMIT_P: %f", MPC_ESO_DISTURBANCE_LIMIT_P);
    }
    if (config["MPC_ESO_DISTURBANCE_LIMIT_U"]) {
        MPC_ESO_DISTURBANCE_LIMIT_U = config["MPC_ESO_DISTURBANCE_LIMIT_U"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded MPC_ESO_DISTURBANCE_LIMIT_U: %f", MPC_ESO_DISTURBANCE_LIMIT_U);
    }
    if (config["MPC_ESO_COMPENSATION_START_TIME"]) {
        MPC_ESO_COMPENSATION_START_TIME = config["MPC_ESO_COMPENSATION_START_TIME"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded MPC_ESO_COMPENSATION_START_TIME: %f", MPC_ESO_COMPENSATION_START_TIME);
    }
    if (config["MPC_ESO_COMPENSATION_TRANSITION_TIME"]) {
        MPC_ESO_COMPENSATION_TRANSITION_TIME = config["MPC_ESO_COMPENSATION_TRANSITION_TIME"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded MPC_ESO_COMPENSATION_TRANSITION_TIME: %f", MPC_ESO_COMPENSATION_TRANSITION_TIME);
    }

    // 扰动补偿方法
    if (config["MPC_ESO_METHOD"]) {
        MPC_ESO_METHOD = config["MPC_ESO_METHOD"].as<std::string>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded MPC_ESO_METHOD: %s", MPC_ESO_METHOD.c_str());
    }

    // 参数化扰动预测参数
    if (config["MPC_ESO_PARAM_WINDOW_SIZE"]) {
        MPC_ESO_PARAM_WINDOW_SIZE = config["MPC_ESO_PARAM_WINDOW_SIZE"].as<int>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded MPC_ESO_PARAM_WINDOW_SIZE: %d", MPC_ESO_PARAM_WINDOW_SIZE);
    }
    if (config["MPC_ESO_PARAM_IDENTIFICATION_INTERVAL"]) {
        MPC_ESO_PARAM_IDENTIFICATION_INTERVAL = config["MPC_ESO_PARAM_IDENTIFICATION_INTERVAL"].as<int>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded MPC_ESO_PARAM_IDENTIFICATION_INTERVAL: %d", MPC_ESO_PARAM_IDENTIFICATION_INTERVAL);
    }
    if (config["MPC_ESO_PARAM_REGULARIZATION"]) {
        MPC_ESO_PARAM_REGULARIZATION = config["MPC_ESO_PARAM_REGULARIZATION"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded MPC_ESO_PARAM_REGULARIZATION: %e", MPC_ESO_PARAM_REGULARIZATION);
    }
    if (config["MPC_ESO_PARAM_OMEGA"]) {
        MPC_ESO_PARAM_OMEGA = config["MPC_ESO_PARAM_OMEGA"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded MPC_ESO_PARAM_OMEGA: %f", MPC_ESO_PARAM_OMEGA);
    }
    if (config["MPC_ESO_USE_PREDICTION_IN_MPC"]) {
        MPC_ESO_USE_PREDICTION_IN_MPC = config["MPC_ESO_USE_PREDICTION_IN_MPC"].as<bool>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded MPC_ESO_USE_PREDICTION_IN_MPC: %s", MPC_ESO_USE_PREDICTION_IN_MPC ? "true" : "false");
    }

    // 终端代价参数
    if (config["MPC_ESO_USE_TERMINAL_COST"]) {
        MPC_ESO_USE_TERMINAL_COST = config["MPC_ESO_USE_TERMINAL_COST"].as<bool>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded MPC_ESO_USE_TERMINAL_COST: %s", MPC_ESO_USE_TERMINAL_COST ? "true" : "false");
    }
    if (config["MPC_ESO_TERMINAL_COST_METHOD"]) {
        MPC_ESO_TERMINAL_COST_METHOD = config["MPC_ESO_TERMINAL_COST_METHOD"].as<std::string>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded MPC_ESO_TERMINAL_COST_METHOD: %s", MPC_ESO_TERMINAL_COST_METHOD.c_str());
    }
    if (config["MPC_ESO_TERMINAL_COST_SCALE"]) {
        MPC_ESO_TERMINAL_COST_SCALE = config["MPC_ESO_TERMINAL_COST_SCALE"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded MPC_ESO_TERMINAL_COST_SCALE: %f", MPC_ESO_TERMINAL_COST_SCALE);
    }
    if (config["MPC_ESO_TERMINAL_COST_ADAPTIVE_MIN"]) {
        MPC_ESO_TERMINAL_COST_ADAPTIVE_MIN = config["MPC_ESO_TERMINAL_COST_ADAPTIVE_MIN"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded MPC_ESO_TERMINAL_COST_ADAPTIVE_MIN: %f", MPC_ESO_TERMINAL_COST_ADAPTIVE_MIN);
    }
    if (config["MPC_ESO_TERMINAL_COST_ADAPTIVE_MAX"]) {
        MPC_ESO_TERMINAL_COST_ADAPTIVE_MAX = config["MPC_ESO_TERMINAL_COST_ADAPTIVE_MAX"].as<double>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded MPC_ESO_TERMINAL_COST_ADAPTIVE_MAX: %f", MPC_ESO_TERMINAL_COST_ADAPTIVE_MAX);
    }

    // MPC-ESO专用权重矩阵
    if (config["MPC_ESO_PREDICTION_HORIZON"]) {
        MPC_ESO_PREDICTION_HORIZON = config["MPC_ESO_PREDICTION_HORIZON"].as<int>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded MPC_ESO_PREDICTION_HORIZON: %d", MPC_ESO_PREDICTION_HORIZON);
    }
    if (config["MPC_ESO_CONTROL_HORIZON"]) {
        MPC_ESO_CONTROL_HORIZON = config["MPC_ESO_CONTROL_HORIZON"].as<int>();
        RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded MPC_ESO_CONTROL_HORIZON: %d", MPC_ESO_CONTROL_HORIZON);
    }
    if (config["MPC_ESO_Q_THETA_INTEGRAL"]) {
        auto arr = config["MPC_ESO_Q_THETA_INTEGRAL"].as<std::vector<double>>();
        if (arr.size() >= 16) {
            MPC_ESO_Q_THETA_INTEGRAL << arr[0],  arr[1],  arr[2],  arr[3],
                                        arr[4],  arr[5],  arr[6],  arr[7],
                                        arr[8],  arr[9],  arr[10], arr[11],
                                        arr[12], arr[13], arr[14], arr[15];
            RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded MPC_ESO_Q_THETA_INTEGRAL matrix");
        }
    }
    if (config["MPC_ESO_R_THETA_INTEGRAL"]) {
        auto arr = config["MPC_ESO_R_THETA_INTEGRAL"].as<std::vector<double>>();
        if (arr.size() >= 4) {
            MPC_ESO_R_THETA_INTEGRAL << arr[0], arr[1],
                                        arr[2], arr[3];
            RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded MPC_ESO_R_THETA_INTEGRAL matrix");
        }
    }
    if (config["MPC_ESO_RD_THETA_INTEGRAL"]) {
        auto arr = config["MPC_ESO_RD_THETA_INTEGRAL"].as<std::vector<double>>();
        if (arr.size() >= 4) {
            MPC_ESO_RD_THETA_INTEGRAL << arr[0], arr[1],
                                         arr[2], arr[3];
            RCLCPP_INFO(rclcpp::get_logger("BalanceController"), "Loaded MPC_ESO_RD_THETA_INTEGRAL matrix");
        }
    }

  }
  catch (const YAML::Exception& e) {
    RCLCPP_ERROR(rclcpp::get_logger("BalanceController"),
                 "YAML parsing error while loading parameter file: %s. Error: %s",
                 file_path.c_str(), e.what());
    throw;
  }
  catch (const std::exception& e) {
    RCLCPP_ERROR(rclcpp::get_logger("BalanceController"),
                 "General error while loading parameter file: %s. Error: %s",
                 file_path.c_str(), e.what());
    throw;
  }
}


void BalanceController::periodic_param_check()
{
    struct stat file_stat;

    if (stat(param_file_path_.c_str(), &file_stat) == 0) {
        if (file_stat.st_mtime != last_param_file_modified_time_) {
            RCLCPP_INFO(this->get_logger(), "Parameter file has been modified, reloading...");

            // 重新加载参数
            ControlConfig temp_config = config_;
            try {
                temp_config.load_from_file(param_file_path_);
            } catch (const std::exception& e) {
                RCLCPP_ERROR_THROTTLE(this->get_logger(), *get_clock(), 2000,
                    "Rejected parameter reload: %s", e.what());
                return;
            }
            // 更新当前配置
            config_ = temp_config;
            sync_vehicle_params_from_config();
            sync_runtime_parameters_from_config();
            notify_parameter_reload();

            last_param_file_modified_time_ = file_stat.st_mtime;
            RCLCPP_INFO(this->get_logger(), "Parameters reloaded successfully");
        }
    }
}

//pygame

// 实现参数重载回调函数
void BalanceController::param_reload_service_callback(
    const std_srvs::srv::Trigger::Request::SharedPtr request,
    std_srvs::srv::Trigger::Response::SharedPtr response)
{
    (void)request; // 避免未使用参数警告

    RCLCPP_INFO(this->get_logger(), "接收到参数重载请求");

    try {
        reload_parameters_from_file();
        response->success = true;
        response->message = "参数重载成功";
        RCLCPP_INFO(this->get_logger(), "参数重载成功完成");
    } catch (const std::exception& e) {
        response->success = false;
        response->message = std::string("参数重载失败: ") + e.what();
        RCLCPP_ERROR(this->get_logger(), "参数重载失败: %s", e.what());
    }
}

// 实现重新加载参数的函数
void BalanceController::reload_parameters_from_file()
{
    if (!std::filesystem::exists(param_file_path_)) {
        RCLCPP_ERROR(this->get_logger(), "参数文件不存在: %s", param_file_path_.c_str());
        throw std::runtime_error("参数文件不存在: " + param_file_path_);
    }

    config_.load_from_file(param_file_path_);
    sync_vehicle_params_from_config();
    sync_runtime_parameters_from_config();
    notify_parameter_reload();
    RCLCPP_INFO(this->get_logger(), "成功重载控制器参数");
}


rcl_interfaces::msg::SetParametersResult BalanceController::parameters_callback(
    const std::vector<rclcpp::Parameter>& parameters)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;

  for (const auto& parameter : parameters) {
    if (parameter.get_name() == "target_phi") {
      config_.TARGET_PHI = parameter.as_double();
      RCLCPP_INFO(
          this->get_logger(),
          "在线更新目标航向角 target_phi=%.6f rad (%.2f deg)",
          config_.TARGET_PHI,
          config_.TARGET_PHI * 180.0 / M_PI);
      continue;
    }

    if (parameter.get_name() == "phi_reference_mode") {
      const std::string mode = parameter.as_string();
      if (mode != "initial_phi" && mode != "target_phi") {
        result.successful = false;
        result.reason =
            "phi_reference_mode must be 'initial_phi' or 'target_phi'";
        return result;
      }

      config_.PHI_REFERENCE_MODE = mode;
      RCLCPP_INFO(
          this->get_logger(),
          "在线更新航向参考模式 phi_reference_mode=%s",
          config_.PHI_REFERENCE_MODE.c_str());
      continue;
    }

    if (parameter.get_name() == "vehicle_state_source") {
      if (!set_vehicle_state_source(parameter.as_string())) {
        result.successful = false;
        result.reason = "vehicle_state_source must be 'ins' or 'imu'";
        return result;
      }
      continue;
    }

    if (parameter.get_name() == "drive_motor_control_mode") {
      std::string mode = parameter.as_string();
      std::transform(mode.begin(), mode.end(), mode.begin(),
                     [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
      if (mode != "front_only" && mode != "rear_only" && mode != "both") {
        result.successful = false;
        result.reason = "drive_motor_control_mode must be 'front_only', 'rear_only' or 'both'";
        return result;
      }
      config_.DRIVE_MOTOR_CONTROL_MODE = mode;
      RCLCPP_INFO(this->get_logger(), "在线更新驱动电机控制模式 drive_motor_control_mode=%s",
                  config_.DRIVE_MOTOR_CONTROL_MODE.c_str());
      continue;
    }

    if (parameter.get_name() == "rear_motor_enabled") {
      config_.REAR_MOTOR_ENABLED = parameter.as_bool();
      RCLCPP_INFO(this->get_logger(), "在线更新后轮电机开关 rear_motor_enabled=%d",
                  config_.REAR_MOTOR_ENABLED);
      continue;
    }

    if (parameter.get_name() == "rear_motor_torque_scale") {
      config_.REAR_MOTOR_TORQUE_SCALE = parameter.as_double();
      RCLCPP_INFO(this->get_logger(), "在线更新后轮扭矩比例 rear_motor_torque_scale=%.3f",
                  config_.REAR_MOTOR_TORQUE_SCALE);
      continue;
    }

    if (parameter.get_name() == "rear_motor_static_friction_torque") {
      config_.REAR_MOTOR_STATIC_FRICTION_TORQUE = std::abs(parameter.as_double());
      RCLCPP_INFO(this->get_logger(), "在线更新后轮静摩擦补偿 rear_motor_static_friction_torque=%.3f",
                  config_.REAR_MOTOR_STATIC_FRICTION_TORQUE);
      continue;
    }

    if (parameter.get_name() == "can3_sensor_mode") {
      std::string mode = parameter.as_string();
      std::transform(mode.begin(), mode.end(), mode.begin(),
                     [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
      if (mode != "imu" && mode != "ins") {
        result.successful = false;
        result.reason = "can3_sensor_mode must be 'imu' or 'ins'";
        return result;
      }
      config_.CAN3_SENSOR_MODE = mode;
      RCLCPP_INFO(this->get_logger(), "在线更新CAN3传感器模式 can3_sensor_mode=%s",
                  config_.CAN3_SENSOR_MODE.c_str());
      continue;
    }

    if (parameter.get_name() == "intent_control_enabled") {
      config_.INTENT_CONTROL_ENABLED = parameter.as_bool();
      continue;
    }
  }

  return result;
}

void BalanceController::sync_runtime_parameters_from_config()
{
  std::vector<rclcpp::Parameter> parameters;
  parameters.emplace_back("target_phi", config_.TARGET_PHI);
  parameters.emplace_back("phi_reference_mode", config_.PHI_REFERENCE_MODE);
  parameters.emplace_back("vehicle_state_source", config_.VEHICLE_STATE_SOURCE);
  parameters.emplace_back("drive_motor_control_mode", config_.DRIVE_MOTOR_CONTROL_MODE);
  parameters.emplace_back("rear_motor_enabled", config_.REAR_MOTOR_ENABLED);
  parameters.emplace_back("rear_motor_torque_scale", config_.REAR_MOTOR_TORQUE_SCALE);
  parameters.emplace_back("rear_motor_static_friction_torque", config_.REAR_MOTOR_STATIC_FRICTION_TORQUE);
  parameters.emplace_back("can3_sensor_mode", config_.CAN3_SENSOR_MODE);
  parameters.emplace_back("intent_control_enabled", config_.INTENT_CONTROL_ENABLED);
  this->set_parameters(parameters);
}



}  // namespace balance_assist_controller
