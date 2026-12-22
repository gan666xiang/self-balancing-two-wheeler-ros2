#include "balance_assist_controller/balance_controller.hpp"
#include "pure_eps_bench.hpp"
#include <algorithm>
#include <cmath>

namespace balance_assist_controller {
void BalanceController::pure_eps_bench_tick() {
  constexpr double deg=M_PI/180.0;
  constexpr double travel_deg=5.0;
  constexpr double step_deg=0.1;  // 10 degrees/s at the nominal timer period
  auto& b=*pure_bench_;
  const auto now_ns=now().nanoseconds();
  const auto fresh=[now_ns](int64_t stamp) {
    return stamp>0 && stamp<=now_ns && now_ns-stamp<=100000000;
  };
  // A second controller must never be overridden by test or disable frames.
  if (count_publishers(motor_commands_publisher_->get_topic_name())>1) {
    b.tripped=true;
    RCLCPP_ERROR_THROTTLE(get_logger(),*get_clock(),2000,"Pure EPS bench: another motorcommands publisher");
    return;
  }
  const double rpm=cached_rear_wheel_angular_vel_*60.0/(2*M_PI);
  const double speed=std::abs(rpm)<config_.MOTOR_RPM_DEADBAND ? 0.0 :
      config_.DRIVE_RPM_SIGN*cached_rear_wheel_angular_vel_*config_.WHEEL_RADIUS/config_.DRIVE_GEAR_RATIO;
  const double feedback=cached_eps_actual_angle_;
  bool ready=!b.tripped && !vehicle_is_falling_ && is_active_vehicle_state_source(VehicleStateSource::IMU)
      && fresh(b.imu_ns) && fresh(b.eps_ns) && fresh(b.rear_ns) && b.rate_ready
      && std::isfinite(speed) && std::abs(speed)<=0.05 && std::isfinite(feedback)
      && std::abs(feedback)<=travel_deg+0.5 && std::abs(b.pitch)<15.0*deg
      && config_.EXPERIMENT_SAFETY_ENABLED && std::abs(robot_state_.theta)<=config_.SAFETY_MAX_ROLL_DEG*deg
      && config_.TARGET_SPEED==0 && config_.INITIAL_TARGET_SPEED==0 && config_.FINAL_TARGET_SPEED==0
      && !config_.STEERING_COMMAND_DELAY_ENABLED && !config_.STEERING_COMMAND_FIRST_ORDER_ENABLED;
  double requested=0;
  if (ready) {
    if (!b.active) b.last_eps_deg=std::clamp(feedback,-travel_deg,travel_deg);
    eso_tcn_roll::Input in{};
    in.state={robot_state_.theta,b.p};
    in.speed=speed;
    in.yaw_rate=b.r;
    in.measured_steer=feedback*deg;
    in.previous_command=b.last_eps_deg*deg;
    in.steering_rate_ready=true;
    in.reference.fill({config_.TARGET_THETA,0});
    const auto result=b.model.step(in);
    ready=result.selected_valid;
    if (ready) {
      const double candidate=result.selected.front()/deg;
      ready=std::isfinite(candidate);
      if (ready) {
        const double target=std::clamp(candidate,-travel_deg,travel_deg);
        requested=std::clamp(target,b.last_eps_deg-step_deg,b.last_eps_deg+step_deg);
        b.last_eps_deg=requested;
        RCLCPP_INFO_THROTTLE(get_logger(),*get_clock(),250,
            "Pure EPS bench: theta-ref=%.2f deg, candidate=%.2f EPS deg, command=%.2f deg, feedback=%.2f deg",
            (in.state.theta-config_.TARGET_THETA)/deg,candidate,requested,feedback);
      }
    }
  }
  if (!ready) {
    if (b.active) b.tripped=true;
    b.model.reset();
    RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,
        "Pure EPS bench: output disabled (%s)", b.tripped?"latched; restart after inspection":"waiting for stationary fresh inputs and zero speed targets");
  }
  b.active=ready;
  publish_motor_command(0,requested*deg,get_time_seconds(),ready);
}
}
