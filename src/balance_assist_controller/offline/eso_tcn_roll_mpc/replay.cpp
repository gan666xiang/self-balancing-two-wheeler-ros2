#include "model.hpp"
#include <cmath>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
using namespace eso_tcn_roll;

int main(int argc, char** argv) try {
  const bool tcn = argc == 2 && std::string(argv[1]) == "--eso-tcn";
  const bool eso = tcn || (argc == 2 && std::string(argv[1]) == "--eso");
  if (argc != 1 && !eso) throw std::runtime_error("usage: roll_replay [--eso|--eso-tcn]");
  Parameters m{};
  if (!(std::cin >> m.mass >> m.gravity >> m.height >> m.inertia >> m.lf >> m.lr >>
        m.cf >> m.cr >> m.speed_floor >> m.max_speed >> m.max_roll >> m.steer_limit))
    throw std::runtime_error("expected a 12-value model header");
  Model model(m, tcn ? Mode::eso_tcn : eso ? Mode::eso_only : Mode::pure);
  std::cout << std::setprecision(17)
            << "tick,status,solved,selected_valid,solver_status,eta,box,compute_ms,a,b,c,measured_a,measured_b,measured_c";
  if (eso) std::cout << ",observer_status,boundary,p_prior,innovation,p_post,d_hat,nominal_previous";
  if (tcn) {
    std::cout << ",tcn_status,history_count,inference_ms";
    for (int i=0;i<10;++i) std::cout << ",feature" << i << ",normalized" << i;
    for (int j=0;j<horizon;++j) std::cout << ",correction" << j << ",D" << j;
  }
  for (int j=0; j<horizon; ++j)
    std::cout << ",ff" << j << ",raw" << j << ",u" << j << ",theta" << j+1 << ",p" << j+1;
  std::cout << '\n';
  std::string line;
  std::getline(std::cin,line);
  std::optional<long long> previous_tick;
  while (std::getline(std::cin,line)) {
    std::istringstream row(line);
    long long tick; int available;
    if (!(row >> tick >> available) || (available!=0 && available!=1) || tick < 0 ||
        (!eso && previous_tick && tick <= *previous_tick))
      throw std::runtime_error("invalid input tick");
    const char* boundary = "continuous";
    if (!previous_tick) boundary = "start";
    else if (tick <= *previous_tick) boundary = "clock_rollback";
    else if (tick - *previous_tick != 1) boundary = "tick_gap";
    if (std::string_view(boundary) != "continuous") model.reset();
    previous_tick=tick;
    Result out;
    if (!available) { model.reset(); out.status="missing_input"; out.observer.status="missing_input"; }
    else {
      Input in{};
      if (!(row >> in.state.theta >> in.state.p >> in.speed >> in.yaw_rate >>
            in.measured_steer >> in.previous_command >> in.steering_rate_ready))
        throw std::runtime_error("invalid observations");
      for (auto& ref : in.reference)
        if (!(row >> ref.theta >> ref.p)) throw std::runtime_error("expected 16 reference states");
      if (tcn && !(row >> in.tcn.query_ns >> in.tcn.imu_ns))
        throw std::runtime_error("expected TCN query_ns imu_ns");
      out=model.step(in);
    }
    std::string extra;
    if (row >> extra) throw std::runtime_error("unexpected trailing input");
    std::cout << tick << ',' << out.status << ',' << out.solved << ',' << out.selected_valid << ',' << out.solver_status;
    if (!out.solver_status) {
      for (int i=0;i<9;++i) std::cout << ",nan";
    } else {
      std::cout << ',' << out.certificate_eta << ',' << out.box_violation << ',' << out.elapsed_ms
                << ',' << out.reference.a << ',' << out.reference.b << ',' << out.reference.c
                << ',' << out.measured.a << ',' << out.measured.b << ',' << out.measured.c;
    }
    if (eso) {
      const auto& obs = out.observer;
      std::cout << ',' << obs.status << ',' << boundary;
      if (std::string_view(obs.status) == "initialized" || std::string_view(obs.status) == "updated")
        std::cout << ',' << obs.prior << ',' << obs.innovation << ',' << obs.posterior
                  << ',' << obs.disturbance << ',' << obs.nominal_previous;
      else
        std::cout << ",nan,nan,nan,nan,nan";
    }
    if (tcn) {
      const auto& result = out.tcn;
      std::cout << ',' << result.status << ',' << result.count << ',' << result.inference_ms;
      for (int i=0;i<10;++i) {
        if (result.count) std::cout << ',' << result.feature[i] << ',' << result.normalized[i];
        else std::cout << ",nan,nan";
      }
      for (int j=0;j<horizon;++j) std::cout << ',' << result.correction[j] << ',' << result.total[j];
    }
    if (!out.solver_status) {
      for (int i=0; i<5*horizon; ++i) std::cout << ",nan";
    } else {
      for (int j=0; j<horizon; ++j)
        std::cout << ',' << out.feedforward[j] << ',' << out.raw[j] << ',' << out.selected[j]
                  << ',' << out.predicted[j].theta << ',' << out.predicted[j].p;
    }
    std::cout << '\n';
  }
} catch (const std::exception& e) {
  std::cerr << e.what() << '\n';
  return 1;
}
