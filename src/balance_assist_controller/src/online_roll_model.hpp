#pragma once
#include "balance_assist_controller/balance_controller.hpp"
#include "../offline/eso_tcn_roll_mpc/model.hpp"

namespace balance_assist_controller {
inline std::unique_ptr<eso_tcn_roll::Model> make_online_roll_model(const ControlConfig& c) {
  using namespace eso_tcn_roll;
  Mode mode;
  if (c.roll_mpc_algorithm == "MPC") mode = Mode::pure;
  else if (c.roll_mpc_algorithm == "ESO_MPC") mode = Mode::eso_only;
  else if (c.roll_mpc_algorithm == "ESO_TCN_MPC") mode = Mode::eso_tcn;
  else throw std::invalid_argument("Unknown ROLL_MPC.ALGORITHM: " + c.roll_mpc_algorithm);
  // This vehicle config supplies one axle cornering stiffness for the reduced model.
  Parameters params{c.MASS,c.GRAVITY,c.MODEL_H,c.MODEL_I_XX,c.MODEL_L_F,c.MODEL_L_R,
      c.MODEL_C_ALPHA_F,c.MODEL_C_ALPHA_F,0.3,c.SAFETY_MAX_SPEED_MPS,
      c.SAFETY_MAX_ROLL_DEG*M_PI/180,c.MAX_STEER,
      c.roll_q_theta,c.roll_q_p,c.roll_r,c.roll_eso_bandwidth,true,c.MPC_ESO_DISTURBANCE_LIMIT_P,
      c.roll_tcn_correction_limit,c.roll_tcn_correction_rate};
  return std::make_unique<Model>(params,mode);
}
}
