#pragma once
#include "roll_eso.hpp"
#include "tcn.hpp"
#include <array>
#include <optional>
#include <limits>

namespace eso_tcn_roll {
constexpr int horizon = 15;
constexpr double dt = 0.01;
struct Parameters {
  double mass, gravity, height, inertia, lf, lr, cf, cr;
  double speed_floor, max_speed, max_roll, steer_limit;
  double q_theta = 100000, q_p = 4000, r = 3000, eso_bandwidth = 5;
  bool online = false;
  double eso_limit = std::numeric_limits<double>::max();
  double tcn_correction_limit = 5.0, tcn_correction_rate = 25.0;
};
struct State { double theta, p; };
struct Input {
  State state;
  double speed, yaw_rate, measured_steer, previous_command;
  bool steering_rate_ready;
  std::array<State, horizon+1> reference;
  TcnInput tcn{};
  double observer_dt = dt;  // The MPC prediction grid still uses nominal dt.
};
struct Tangent { double a, b, c; };
using Plan = std::array<double, horizon>;
enum class Mode { pure, eso_only, eso_tcn };
struct Result {
  ObserverResult observer{};
  TcnResult tcn{};
  const char* status = "bad_input";
  Tangent reference{}, measured{};
  Plan feedforward{}, raw{}, selected{};
  std::array<State, horizon> predicted{};
  bool solved = false, selected_valid = false;
  int solver_status = 0;
  double certificate_eta = 0, box_violation = 0, elapsed_ms = 0;
};
class Model {
public:
  explicit Model(Parameters parameters, Mode mode = Mode::pure);
  Result step(const Input& input);
  void reset() { previous_.reset(); observer_.reset(); tcn_.reset(); applied_correction_.fill(0.0); }
private:
  Parameters model_;
  Mode mode_;
  TcnHistory tcn_;
  Plan applied_correction_{};
  RollEso observer_{dt};
  std::optional<Plan> previous_;
};
}
