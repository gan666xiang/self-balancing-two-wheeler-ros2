#include "model.hpp"
#include "physical_certificate.hpp"
#include <chrono>
#include <memory>
#include <stdexcept>
#include <string_view>

extern "C" void* box_create(int, const double*, double, double*);
extern "C" int box_solve(void*, const double*, const double*, double*, double*, int*, double*);
extern "C" void box_destroy(void*);

namespace eso_tcn_roll {
namespace {
using Eigen::MatrixXd;
using Eigen::VectorXd;
using Clock = std::chrono::steady_clock;
bool finite(std::initializer_list<double> x) {
  return std::all_of(x.begin(), x.end(), [](double v) { return std::isfinite(v); });
}

// Front steer, rear drive. The longitudinal drive force has no direct roll
// moment in the reduced S0 model. vy is fixed at zero; yaw rate is measured.
Tangent linearize(const Parameters& m, double front_slip, double rear_slip,
                  double theta, double steer) {
  const double scale = m.height / m.inertia;
  // MIMO EPS coordinates: positive steer gives dp_dot/dsteer = h*Cf/I at zero.
  const double fy = m.cf * (steer - front_slip);
  const double lateral = fy * std::cos(steer) - m.cr * rear_slip;
  const double mg = m.mass * m.gravity;
  const double a = scale * (mg * std::cos(theta) - lateral * std::sin(theta));
  const double b = scale * std::cos(theta) * (m.cf * std::cos(steer) - fy * std::sin(steer));
  const double acceleration = scale * (mg * std::sin(theta) + lateral * std::cos(theta));
  return {a, b, acceleration - a * theta - b * steer};
}
}
Model::Model(Parameters m, Mode mode) : model_(m), mode_(mode), observer_(dt, m.eso_bandwidth, m.eso_limit) {
  if (!finite({m.mass,m.gravity,m.height,m.inertia,m.lf,m.lr,m.cf,m.cr,
               m.speed_floor,m.max_speed,m.max_roll,m.steer_limit,m.q_theta,m.q_p,m.r,m.eso_bandwidth,m.eso_limit}) ||
      std::min({m.mass,m.gravity,m.height,m.inertia,m.lf,m.lr,m.speed_floor,m.max_roll,m.steer_limit}) <= 0 ||
      m.q_theta < 0 || m.q_p < 0 || m.q_theta + m.q_p <= 0 || m.r <= 0 || m.eso_bandwidth <= 0 || m.eso_limit < 0 ||
      m.max_speed < m.speed_floor || m.cf >= 0 || m.cr >= 0)
    throw std::invalid_argument("invalid rear-drive roll parameters");
  if (m.online && mode == Mode::eso_tcn &&
      (!finite({m.tcn_correction_limit, m.tcn_correction_rate}) ||
       m.tcn_correction_limit < 0 || m.tcn_correction_rate <= 0))
    throw std::invalid_argument("invalid online TCN correction limits");
}

Result Model::step(const Input& in) {
  const auto start = Clock::now();
  const auto& m = model_;
  Result out;
  auto reject = [&](const char* reason) {
    reset();
    out.status = reason;
    if (mode_ != Mode::pure) out.observer.status = reason;
    return out;
  };
  if (!finite({in.state.theta,in.state.p,in.speed,in.yaw_rate,in.measured_steer,in.previous_command}))
    return reject("bad_input");
  for (const auto& ref : in.reference)
    if (!finite({ref.theta,ref.p})) return reject("bad_reference");
  if (in.speed < 0.0 || (!m.online && mode_ != Mode::pure && in.speed < m.speed_floor)) return reject("low_or_reverse_speed");
  if (in.speed > m.max_speed || std::abs(in.state.theta) > m.max_roll ||
      std::abs(in.previous_command) > m.steer_limit + 1e-8)
    return reject("out_of_range");

  // Regularize only the slip calculation near standstill. Keep measured vx intact.
  const double slip_speed = std::max(in.speed, m.speed_floor);
  const double front_slip = m.lf * in.yaw_rate / slip_speed;
  const double rear_slip = -m.lr * in.yaw_rate / slip_speed;
  const double scale = m.height / m.inertia;
  for (int j = 0; j < horizon; ++j) {
    const auto& ref = in.reference[j];
    const double alpha = (in.reference[j+1].p - ref.p) / dt;
    out.feedforward[j] = (alpha - scale*m.mass*m.gravity*ref.theta +
                          scale*(m.cf*front_slip + m.cr*rear_slip)) / (scale*m.cf);
  }
  out.reference = linearize(m,front_slip,rear_slip,in.reference[0].theta,out.feedforward[0]);
  out.measured = linearize(m,front_slip,rear_slip,in.state.theta,in.measured_steer);
  const auto& t = out.reference;
  if (!in.steering_rate_ready) reset();
  if (mode_ != Mode::pure) {
    if (in.steering_rate_ready) {
      const double theta_part = t.a * in.state.theta + t.c;
      if (m.online && in.tcn.live_timer) {
        const double nominal = theta_part + t.b * in.measured_steer;
        out.observer = observer_.update_from_imu(in.state.p, nominal, in.tcn.imu_ns, in.tcn.query_ns);
      } else {
        out.observer = observer_.update(in.state.p, in.measured_steer, theta_part, t.b, in.observer_dt);
      }
      const std::string_view status(out.observer.status);
      if (status == "nonfinite_observer" || status == "invalid_observer_input")
        return reject(out.observer.status);
    } else {
      out.observer.status = "rate_not_ready";
    }
  }
  Plan disturbance{};
  disturbance.fill(out.observer.disturbance);
  if (mode_ == Mode::eso_tcn) {
    if (in.steering_rate_ready) {
      const auto& measured = out.measured;
      out.tcn = tcn_.push(in.tcn, {in.state.theta, in.state.p, in.speed, 0.0, in.yaw_rate,
                                   in.measured_steer, in.previous_command},
                          measured.a*in.state.theta + measured.c, measured.b, out.observer.disturbance);
    }
    if (m.online) {
      const std::string_view status(out.tcn.status);
      const double step = m.tcn_correction_rate * in.observer_dt;
      for (int j = 0; j < horizon; ++j) {
        double target = 0.0;
        if (status == "ready")
          target = std::clamp(out.tcn.correction[j], -m.tcn_correction_limit, m.tcn_correction_limit);
        else if (status == "held_imu" || status == "held_correction")
          target = applied_correction_[j];
        applied_correction_[j] += std::clamp(target - applied_correction_[j], -step, step);
        disturbance[j] += applied_correction_[j];
      }
      out.tcn.total = disturbance;
    } else {
      disturbance = out.tcn.total;
    }
  }
  Eigen::Matrix2d A;
  A << 1, dt, dt*t.a, 1;
  Eigen::Vector2d free(in.state.theta,in.state.p);
  Eigen::Matrix<double,2,horizon> influence = Eigen::Matrix<double,2,horizon>::Zero();
  MatrixXd G(2*horizon,horizon);
  VectorXd error(2*horizon), weights(2*horizon);
  for (int j = 0; j < horizon; ++j) {
    influence = (A * influence).eval();
    influence(1,j) += dt*t.b;
    free = (A * free).eval() + Eigen::Vector2d(0,dt*(t.c + disturbance[j]));
    G.middleRows(2*j,2) = influence;
    error.segment<2>(2*j) = free - Eigen::Vector2d(in.reference[j+1].theta,in.reference[j+1].p);
    weights.segment<2>(2*j) << m.q_theta,m.q_p;
  }
  const MatrixXd weighted = G.transpose()*weights.asDiagonal();
  MatrixXd H = weighted*G;
  H = (0.5*(H + H.transpose())).eval();
  H.diagonal().array() += m.r + 1e-6;
  const VectorXd q = weighted*error - m.r*Eigen::Map<const VectorXd>(out.feedforward.data(),horizon);
  if (!H.allFinite() || !q.allFinite()) return reject("nonfinite_qp");
  const Eigen::Matrix<double,Eigen::Dynamic,Eigen::Dynamic,Eigen::RowMajor> row_major = H;
  double setup_ms = 0;
  std::unique_ptr<void,decltype(&box_destroy)> work(
      box_create(horizon,row_major.data(),m.steer_limit,&setup_ms), &box_destroy);
  std::array<double,50> info{};
  Plan dual{};
  std::array<int,horizon> active{};
  const int flags = box_solve(work.get(),q.data(),nullptr,out.raw.data(),dual.data(),active.data(),info.data());
  work.reset();
  const auto cert = balance_assist_controller::certify_box(H,q,Eigen::Map<VectorXd>(out.raw.data(),horizon),m.steer_limit);
  out.solver_status = static_cast<int>(info[0]);
  out.certificate_eta = cert.eta;
  out.box_violation = cert.box;
  out.solved = flags == 0 && out.solver_status == 1 && cert.valid;
  out.elapsed_ms = std::chrono::duration<double,std::milli>(Clock::now()-start).count();
  if (!m.online && mode_ == Mode::eso_tcn && out.elapsed_ms > dt*1000 &&
      std::string_view(out.tcn.status) == "ready") out.tcn.status = "deadline";
  if (in.steering_rate_ready && out.solved && (m.online || out.elapsed_ms <= dt*1000)) {
    out.selected = out.raw;
    previous_ = out.raw;
    out.selected_valid = true;
    out.status = "ok";
  } else {
    if (previous_) out.selected = *previous_;
    else out.selected.fill(std::clamp(in.previous_command,-m.steer_limit,m.steer_limit));
    out.status = !in.steering_rate_ready ? "rate_not_ready" : (out.solved ? "deadline" : "solver_rejected");
  }
  State x = in.state;
  for (int j=0; j<horizon; ++j) {
    x = {x.theta + dt*x.p, x.p + dt*(t.a*x.theta + t.b*out.selected[j] + (t.c + disturbance[j]))};
    out.predicted[j] = x;
  }
  return out;
}
}
