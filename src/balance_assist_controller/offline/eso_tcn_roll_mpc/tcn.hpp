#pragma once

#include <array>
#include <deque>
#include <cstdint>

namespace eso_tcn_roll {
struct TcnInput {
  std::int64_t query_ns = 0, imu_ns = 0;
  bool live_timer = false;
};
struct TcnResult {
  const char* status = "unavailable";
  std::array<double, 15> correction{}, total{};
  std::array<float, 10> feature{}, normalized{};
  int count = 0;
  double inference_ms = 0;
};
struct TimedTcnFeature {
  std::int64_t imu_ns;
  std::array<float,10> normalized;
};
class TcnHistory {
public:
  void reset();
  TcnResult push(const TcnInput& meta, const std::array<double, 7>& state,
                 double nominal_theta_part, double steer_gain, double eso);
private:
  struct Sample {
    std::int64_t query_ns, imu_ns;
    double p, command, theta_part, steer_gain;
  };
  std::int64_t last_query_ns_ = 0;
  std::deque<Sample> samples_;
  std::deque<TimedTcnFeature> history_;
};
}
