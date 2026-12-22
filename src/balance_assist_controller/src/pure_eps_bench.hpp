// Stationary steering-direction test. All public steering values here use EPS degrees.
#pragma once
#include "../offline/eso_tcn_roll_mpc/model.hpp"

namespace balance_assist_controller {
struct PureEpsBench {
  explicit PureEpsBench(eso_tcn_roll::Parameters p) : model(p) {}
  eso_tcn_roll::Model model;
  double pitch=0, p=0, r=0;
  int64_t imu_ns=0,eps_ns=0,rear_ns=0;
  bool rate_ready=false,active=false,tripped=false;
  double last_eps_deg=0;
};
}
