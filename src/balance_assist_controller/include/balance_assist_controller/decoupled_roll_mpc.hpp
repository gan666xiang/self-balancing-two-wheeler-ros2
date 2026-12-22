#ifndef BALANCE_ASSIST_CONTROLLER__DECOUPLED_ROLL_MPC_HPP_
#define BALANCE_ASSIST_CONTROLLER__DECOUPLED_ROLL_MPC_HPP_

#include <Eigen/Core>
#include <limits>

namespace balance_assist_controller::decoupled_mpc
{
// Independent baseline, copied from the steering portion of the 69a74f1 YAML.
struct Settings
{
  int horizon = 15;
  int control_horizon = 4;
  double q_theta = 500000.0;
  double q_p = 6000.0;
  double r = 0.1;
  double lpf_alpha = 0.5;
};

struct Model
{
  double mass = 151.0;
  double gravity = 9.81;
  double height = 0.3467;
  double inertia = 18.5;
  double cf = -3151.0;  // Signed stiffness, N/rad, following this project's convention.
  double max_steer = 0.698132;  // rad
  double cr = -3151.0;  // N/rad; adapter retains the old Cr=Cf assumption.
  double lf = 0.6985;   // m, CG to front axle
  double lr = 0.66403;  // m, CG to rear axle
};

// Known at the current control sample, held constant within its prediction.
// These are model inputs, not extra optimized states or estimated measurements.
struct Motion
{
  double u = 0.0;   // m/s
  double vy = 0.0;  // m/s
  double r = 0.0;   // rad/s
};

struct Linearization
{
  bool valid = false;
  double delta_reference = std::numeric_limits<double>::quiet_NaN();
  double a = 0.0;
  double b = 0.0;
  Eigen::Matrix2d ad = Eigen::Matrix2d::Zero();
  Eigen::Vector2d bd = Eigen::Vector2d::Zero();
};

struct Result
{
  bool valid = false;
  double command = std::numeric_limits<double>::quiet_NaN();
  double raw = 0.0;
  double clipped = 0.0;
  double delta_reference = 0.0;
  // Contributions to the unconstrained optimum (rad), before clipping/LPF.
  double from_theta = 0.0;
  double from_p = 0.0;
};

bool valid_settings(const Settings& settings);
double roll_acceleration(double theta, double delta, const Model& model,
                         const Motion& motion);
Linearization linearize(double theta_reference, double dt, const Model& model,
                        const Motion& motion);

// Rear-drive roll MPC: x=[theta-theta_reference,p], decision=delta-delta_reference.
// Linearizes the signed tire model about the requested roll equilibrium each
// sample, with current u/vy/r held constant, and discretizes by forward Euler.
// No roll integral, speed decision or EPS dynamics. All angles are rad.
class Controller
{
public:
  void reset();
  Result step(double theta, double p, double theta_reference, double dt,
              const Model& model, const Settings& settings, const Motion& motion);

private:
  bool initialized_ = false;
  double filtered_ = 0.0;
  Settings settings_;
  Model model_;
  double reference_ = 0.0;
};
}  // namespace balance_assist_controller::decoupled_mpc
#endif
