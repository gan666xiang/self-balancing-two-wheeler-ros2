#include "balance_assist_controller/decoupled_roll_mpc.hpp"
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>

namespace dm = balance_assist_controller::decoupled_mpc;
void require(bool value) { if (!value) throw std::runtime_error("check failed"); }

int main(int argc, char** argv)
{
  try {
    dm::Controller controller;
    dm::Settings settings;
    dm::Model model;
    dm::Motion motion;
    if (argc == 2 && std::string(argv[1]) == "--stream") {
      int reset;
      double theta, p, reference, dt;
      std::cout << std::setprecision(17);
      while (std::cin >> reset >> theta >> p >> reference >> dt >> settings.horizon >>
             settings.control_horizon >> settings.q_theta >> settings.q_p >>
             settings.r >> settings.lpf_alpha >> model.max_steer >>
             motion.u >> motion.vy >> motion.r) {
        if (reset) controller.reset();
        const auto start = std::chrono::steady_clock::now();
        const auto r = controller.step(theta, p, reference, dt, model, settings, motion);
        const double us = std::chrono::duration<double, std::micro>(
            std::chrono::steady_clock::now() - start).count();
        std::cout << r.valid << ' ' << r.command << ' ' << r.raw << ' ' << r.clipped
                  << ' ' << r.from_theta << ' ' << r.from_p << ' '
                  << us << ' ' << r.delta_reference << '\n';
      }
      return std::cin.eof() ? 0 : 2;
    }
    require(controller.step(0, 0, 0, .01, model, settings, motion).command == 0);
    // A true nonzero roll target requires a nonzero equilibrium steering angle.
    const auto equilibrium = dm::linearize(.02, .01, model, motion);
    require(equilibrium.valid && equilibrium.delta_reference > 0);
    require(std::abs(dm::roll_acceleration(.02, equilibrium.delta_reference, model, motion)) < 1e-10);
    require(equilibrium.ad(0,0) == 1 && equilibrium.ad(1,1) == 1);
    require(equilibrium.ad(0,1) == .01 && equilibrium.bd(0) == 0);  // Euler, not ZOH.
    {
      dm::Controller at_reference;
      auto no_rate_cost = settings;
      no_rate_cost.lpf_alpha = 1;
      const auto output = at_reference.step(.02, 0, .02, .01, model, no_rate_cost, motion);
      require(output.valid && output.command == equilibrium.delta_reference);
    }
    // The full symbolic vy/r model is exercised even though the ROS adapter
    // currently passes zeros. Check its Jacobian against nonlinear differences.
    const dm::Motion turning{1.5, .03, -.04};
    const auto linear = dm::linearize(-.0174, .01, model, turning);
    require(linear.valid);
    const double eps = 1e-6;
    const double numerical_b = (dm::roll_acceleration(-.0174, linear.delta_reference+eps, model, turning) -
        dm::roll_acceleration(-.0174, linear.delta_reference-eps, model, turning))/(2*eps);
    require(std::abs(linear.b-numerical_b) < 1e-7);
    require(std::abs(dm::roll_acceleration(-.0174, linear.delta_reference, model, turning)) < 1e-10);
    require(!dm::linearize(0, .01, model, dm::Motion{0, .1, 0}).valid);
    require(!dm::linearize(0, .01, model, dm::Motion{-1, .1, 0}).valid);
    require(!dm::linearize(0, .01, model, dm::Motion{NAN, 0, 0}).valid);
    require(!dm::linearize(10, .01, model, motion).valid);  // No feasible equilibrium.
    require(!controller.step(0, 0, 10, .01, model, settings, motion).valid);
    require(controller.step(0, 0, 0, .01, model, settings, motion).command == 0);
    // A wider mechanical limit includes non-monotone delta*cos(delta). Stay on
    // the branch connected to zero, and reject a target past its maximum.
    auto wide = model;
    wide.max_steer = 1.4;
    const double feasible_ref = -wide.cf*.8*std::cos(.8)/(wide.mass*wide.gravity);
    const auto wide_equilibrium = dm::linearize(feasible_ref, .01, wide, motion);
    require(wide_equilibrium.valid && std::abs(wide_equilibrium.delta_reference-.8) < 1e-10);
    require(!dm::linearize(2, .01, wide, motion).valid);
    controller.reset();
    auto r = controller.step(.01, 0, 0, .01, model, settings, motion);
    require(r.valid && r.command > 0);
    require(std::abs(r.raw-r.delta_reference-r.from_theta-r.from_p) < 1e-12);
    controller.reset();
    require(controller.step(0, .1, 0, .01, model, settings, motion).command > 0);
    // With input smoothing disabled, a held error must not accumulate a hidden
    // roll integral. Repeated identical samples have the same optimal command.
    {
      dm::Controller no_integral;
      auto independent = settings;
      independent.lpf_alpha = 1.0;
      const auto first = no_integral.step(.001, 0, 0, .01, model, independent, motion);
      require(first.valid && std::abs(first.raw) < model.max_steer);
      for (int k = 0; k < 1000; ++k) {
        require(no_integral.step(.001, 0, 0, .01, model, independent, motion).raw == first.raw);
      }
      require(no_integral.step(0, 0, 0, .01, model, independent, motion).command == 0.0);
    }
    controller.reset();
    auto saturated = controller.step(1, 10, 0, .01, model, settings, motion);
    require(saturated.valid && saturated.command == model.max_steer);
    // Saturated history cannot bias the next optimizer result, but the LPF
    // still smooths the emitted command. Compare to a fresh controller.
    dm::Controller no_history;
    const auto recovered = controller.step(.001, .01, 0, .01, model, settings, motion);
    const auto independent_raw = no_history.step(.001, .01, 0, .01, model, settings, motion);
    require(recovered.raw == independent_raw.raw);
    require(std::abs(recovered.command - (settings.lpf_alpha * recovered.clipped +
        (1.0-settings.lpf_alpha) * saturated.command)) < 1e-12);
    auto bad = controller.step(NAN, 0, 0, .01, model, settings, motion);
    require(!bad.valid && std::isnan(bad.command));
    require(controller.step(0, 0, 0, .01, model, settings, motion).command == 0);
    require(!controller.step(0, 0, 0, 0, model, settings, motion).valid);
    controller.step(.1, 1, 0, .01, model, settings, motion);
    dm::Controller fresh;
    settings.r *= 2;
    require(controller.step(.02, .1, 0, .01, model, settings, motion).command ==
            fresh.step(.02, .1, 0, .01, model, settings, motion).command);
    fresh.reset();
    require(controller.step(.02, .1, .02, .01, model, settings, motion).command ==
            fresh.step(.02, .1, .02, .01, model, settings, motion).command);
    model.height *= 1.1;
    fresh.reset();
    require(controller.step(.02, .1, .02, .01, model, settings, motion).command ==
            fresh.step(.02, .1, .02, .01, model, settings, motion).command);
    settings.horizon = 0;
    require(!dm::valid_settings(settings));
    require(!controller.step(0, 0, 0, .01, model, settings, motion).valid);
    settings = {};
    settings.control_horizon = settings.horizon + 1;
    require(!dm::valid_settings(settings));
    settings = {};
    settings.r = -1;
    require(!dm::valid_settings(settings));
    settings = {};
    settings.q_p = INFINITY;
    require(!dm::valid_settings(settings));
    std::cout << "PASS true-reference equilibrium, Euler, vy/r Jacobian, infeasible targets, sign, no roll integral, saturation, decomposition, invalid inputs, reset, hot-update isolation\n";
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
