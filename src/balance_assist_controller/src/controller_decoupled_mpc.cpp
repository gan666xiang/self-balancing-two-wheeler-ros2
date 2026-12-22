#include "balance_assist_controller/balance_controller.hpp"

#include <limits>

namespace balance_assist_controller
{
double BalanceController::decoupled_roll_mpc_discrete(const RobotState& state, double dt)
{
  // Model assumptions, NOT zero-valued measurements. Keep the symbols explicit;
  // never overwrite RobotState.v/r or feed measured yaw rate into this mode.
  constexpr double vy_now = 0.0;  // m/s
  constexpr double r_now = 0.0;   // rad/s
  const decoupled_mpc::Motion motion{state.u, vy_now, r_now};
  // Only rear-drive is represented by this diagnostic baseline.
  if (config_.DRIVE_MOTOR_CONTROL_MODE != "rear_only" || !config_.REAR_MOTOR_ENABLED) {
    decoupled_roll_mpc_.reset();
    RCLCPP_ERROR_THROTTLE(this->get_logger(), *get_clock(), 2000,
        "MPC_ROLL_DECOUPLED requires rear_only and REAR_MOTOR_ENABLED");
    return std::numeric_limits<double>::quiet_NaN();
  }
  const decoupled_mpc::Model model{config_.MASS, config_.GRAVITY, config_.MODEL_H,
      config_.MODEL_I_XX, config_.MODEL_C_ALPHA_F, config_.MAX_STEER,
      config_.MODEL_C_ALPHA_F, config_.MODEL_L_F, config_.MODEL_L_R};
  const auto result = decoupled_roll_mpc_.step(state.theta, state.p,
      config_.TARGET_THETA, dt, model, config_.MPC_ROLL_DECOUPLED, motion);
  constexpr double rad_to_deg = 180.0 / 3.14159265358979323846;
  if (result.valid) {
    RCLCPP_INFO_THROTTLE(this->get_logger(), *get_clock(), 1000,
        "MPC_ROLL_DECOUPLED: e_theta=%.4fdeg p=%.4fdeg/s delta_ref=%.3fdeg "
        "parts(theta,p)=(%.3f,%.3f)deg raw=%.3f clip=%.3f cmd=%.3fdeg "
        "u=%.3fm/s model_vy=%.1fm/s model_r=%.1frad/s (fixed)",
        (state.theta-config_.TARGET_THETA)*rad_to_deg, state.p*rad_to_deg,
        result.delta_reference*rad_to_deg,
        result.from_theta*rad_to_deg, result.from_p*rad_to_deg,
        result.raw*rad_to_deg,
        result.clipped*rad_to_deg, result.command*rad_to_deg, motion.u, vy_now, r_now);
  } else {
    RCLCPP_ERROR_THROTTLE(this->get_logger(), *get_clock(), 2000,
        "MPC_ROLL_DECOUPLED invalid input/configuration, unavailable equilibrium or numerical failure");
  }
  return result.command;
}
}  // namespace balance_assist_controller
