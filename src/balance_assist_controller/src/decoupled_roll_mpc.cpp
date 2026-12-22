#include "balance_assist_controller/decoupled_roll_mpc.hpp"

#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <tuple>

namespace balance_assist_controller::decoupled_mpc
{
namespace
{
auto values(const Settings& s)
{
  return std::make_tuple(s.horizon, s.control_horizon, s.q_theta, s.q_p,
                         s.r, s.lpf_alpha);
}
auto values(const Model& m)
{
  return std::make_tuple(m.mass, m.gravity, m.height, m.inertia, m.cf, m.max_steer,
                         m.cr, m.lf, m.lr);
}
bool valid_model(const Model& m)
{
  return std::isfinite(m.mass) && m.mass > 0 &&
         std::isfinite(m.gravity) && m.gravity > 0 &&
         std::isfinite(m.height) && m.height > 0 &&
         std::isfinite(m.inertia) && m.inertia > 0 &&
         std::isfinite(m.cf) && m.cf < 0 &&
         std::isfinite(m.cr) && m.cr < 0 &&
         std::isfinite(m.lf) && m.lf > 0 &&
         std::isfinite(m.lr) && m.lr > 0 &&
         std::isfinite(m.max_steer) && m.max_steer > 0 &&
         m.max_steer < 1.5707963267948966;
}

bool slip_ratios(const Model& model, const Motion& motion, double& front, double& rear)
{
  if (!std::isfinite(motion.u) || !std::isfinite(motion.vy) ||
      !std::isfinite(motion.r)) return false;
  if (motion.vy == 0.0 && motion.r == 0.0) {
    // Explicit algebraic reduction at rest; never evaluate 0/0. This does not
    // assert that a moving tire model is physically validated at zero speed.
    front = rear = 0.0;
    return true;
  }
  // Nonzero lateral motion uses the forward-driving slip model. Do not invent
  // a minimum speed, silently clamp the ratios, or implement a reverse model.
  if (motion.u <= 0.0) return false;
  front = (motion.vy + model.lf * motion.r) / motion.u;
  rear = (motion.vy - model.lr * motion.r) / motion.u;
  return std::isfinite(front) && std::isfinite(rear);
}

constexpr int kBisectionIterations = 60;  // Fixed upper bound on root-finding work.
constexpr double kForceRelativeTolerance = 1e-10;
constexpr double kMinimumRelativeSteerSlope = 1e-6;
}  // namespace

double roll_acceleration(double theta, double delta, const Model& model,
                         const Motion& motion)
{
  double front = 0.0, rear = 0.0;
  if (!valid_model(model) || !std::isfinite(theta) || !std::isfinite(delta) ||
      !slip_ratios(model, motion, front, rear)) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  return model.height / model.inertia * (model.mass * model.gravity * theta +
      model.cf * (delta - front) * std::cos(delta) - model.cr * rear);
}

Linearization linearize(double reference, double dt, const Model& model,
                        const Motion& motion)
{
  Linearization result;
  double front = 0.0, rear = 0.0;
  if (!valid_model(model) || !std::isfinite(reference) ||
      !std::isfinite(dt) || dt <= 0.0 || dt > 0.1 ||
      !slip_ratios(model, motion, front, rear)) return result;

  const auto slope = [front](double delta) {
    return std::cos(delta) - (delta - front) * std::sin(delta);
  };
  const auto force = [&](double delta) {
    return model.mass * model.gravity * reference +
        model.cf * (delta - front) * std::cos(delta) - model.cr * rear;
  };
  // Use only the monotone steering branch connected to delta=0, where slope>0.
  // On each side of zero, slope=0 is equivalent to delta-cot(delta)=front;
  // the latter is strictly increasing, so at most one turning point exists.
  double left = -model.max_steer, right = model.max_steer;
  for (double* bound : {&left, &right}) {
    if (slope(*bound) <= 0.0) {
      double inside = 0.0, outside = *bound;
      for (int i = 0; i < kBisectionIterations; ++i) {
        const double middle = 0.5 * (inside + outside);
        if (slope(middle) > 0.0) inside = middle;
        else outside = middle;
      }
      *bound = inside;
    }
  }
  const double tolerance = kForceRelativeTolerance * (1.0 +
      std::abs(model.mass * model.gravity * reference) +
      std::abs(model.cf * front) + std::abs(model.cr * rear));
  if (!std::isfinite(tolerance) || !std::isfinite(force(left)) ||
      !std::isfinite(force(right)) || force(left) < -tolerance ||
      force(right) > tolerance) return result;

  double delta_reference = 0.0;
  if (std::abs(force(0.0)) > tolerance) {
    for (int i = 0; i < kBisectionIterations; ++i) {
      const double middle = 0.5 * (left + right);
      if (force(middle) > 0.0) left = middle;  // cf<0: force decreases on this branch.
      else right = middle;
    }
    delta_reference = 0.5 * (left + right);
  }
  if (std::abs(force(delta_reference)) > tolerance ||
      slope(delta_reference) <= kMinimumRelativeSteerSlope) return result;

  result.delta_reference = delta_reference;
  result.a = model.mass * model.gravity * model.height / model.inertia;
  result.b = model.height * model.cf / model.inertia * slope(delta_reference);
  result.ad << 1.0, dt, dt * result.a, 1.0;
  result.bd << 0.0, dt * result.b;  // Forward Euler, as requested (not exact ZOH).
  result.valid = result.ad.allFinite() && result.bd.allFinite();
  return result;
}

bool valid_settings(const Settings& s)
{
  return s.horizon >= 1 && s.horizon <= 100 && s.control_horizon >= 1 &&
         s.control_horizon <= s.horizon && s.control_horizon <= 50 &&
         std::isfinite(s.q_theta) && s.q_theta >= 0 &&
         std::isfinite(s.q_p) && s.q_p >= 0 && s.q_theta + s.q_p > 0 &&
         std::isfinite(s.r) && s.r > 0 &&
         std::isfinite(s.lpf_alpha) && s.lpf_alpha > 0 && s.lpf_alpha <= 1;
}

void Controller::reset()
{
  initialized_ = false;
  filtered_ = 0.0;
}

Result Controller::step(double theta, double p, double reference, double dt,
                        const Model& model, const Settings& settings, const Motion& motion)
{
  Result result;
  if (!valid_settings(settings) || !valid_model(model) ||
      !std::isfinite(theta) || !std::isfinite(p) || !std::isfinite(reference) ||
      !std::isfinite(dt) || dt <= 0 || dt > 0.1) {
    reset();
    return result;  // NaN command enters the node's existing latched stop path.
  }
  if (initialized_ && (values(settings) != values(settings_) ||
                      values(model) != values(model_) || reference != reference_)) {
    reset();
  }
  const auto operating_point = linearize(reference, dt, model, motion);
  if (!operating_point.valid) {
    reset();
    return result;
  }
  const auto& ad = operating_point.ad;
  const auto& bd = operating_point.bd;
  result.delta_reference = operating_point.delta_reference;

  const int n = settings.horizon;
  const int m = settings.control_horizon;
  Eigen::MatrixXd phi(2 * n, 2);
  Eigen::MatrixXd gamma(2 * n, m);
  Eigen::Matrix2d power = Eigen::Matrix2d::Identity();
  Eigen::MatrixXd sensitivity = Eigen::MatrixXd::Zero(2, m);
  for (int k = 0; k < n; ++k) {
    power = (ad * power).eval();
    sensitivity = (ad * sensitivity).eval();
    // Hold the last decision constant after the control horizon, as in old MPC.
    sensitivity.col(std::min(k, m - 1)) += bd;
    phi.middleRows(2 * k, 2) = power;
    gamma.middleRows(2 * k, 2) = sensitivity;
  }
  Eigen::MatrixXd weighted_gamma = gamma;
  for (int k = 0; k < n; ++k) {
    weighted_gamma.row(2 * k) *= settings.q_theta;
    weighted_gamma.row(2 * k + 1) *= settings.q_p;
  }
  Eigen::MatrixXd h = gamma.transpose() * weighted_gamma;
  // Retain the old 1e-6 Hessian regularization for comparison.
  h.diagonal().array() += settings.r + 1e-6;
  Eigen::MatrixXd rhs = Eigen::MatrixXd::Zero(m, 2);
  rhs.col(0) = -weighted_gamma.transpose() * phi.col(0) * (theta - reference);
  rhs.col(1) = -weighted_gamma.transpose() * phi.col(1) * p;
  if (!h.allFinite() || !rhs.allFinite()) {
    reset();
    return result;
  }
  Eigen::LDLT<Eigen::MatrixXd> factor(h);
  if (factor.info() != Eigen::Success || !factor.isPositive()) {
    reset();
    return result;
  }
  const Eigen::MatrixXd contribution = factor.solve(rhs);
  if (factor.info() != Eigen::Success || !contribution.allFinite() ||
      (h * contribution - rhs).norm() > 1e-7 * (1.0 + rhs.norm())) {
    reset();
    return result;
  }
  result.from_theta = contribution(0, 0);
  result.from_p = contribution(0, 1);
  result.raw = result.delta_reference + contribution.row(0).sum();
  if (!std::isfinite(result.raw)) {
    reset();
    return Result{};
  }
  result.clipped = std::clamp(result.raw, -model.max_steer, model.max_steer);
  result.command = initialized_ ? settings.lpf_alpha * result.clipped +
      (1.0 - settings.lpf_alpha) * filtered_ : result.clipped;
  result.valid = true;
  // Post-solve clipping is not a constrained MPC. Only the output LPF keeps
  // command history; the unconstrained optimum depends on this sample alone.
  filtered_ = result.command;
  settings_ = settings;
  model_ = model;
  reference_ = reference;
  initialized_ = true;
  return result;
}
}  // namespace balance_assist_controller::decoupled_mpc
