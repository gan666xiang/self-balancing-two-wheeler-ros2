#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <optional>

namespace eso_tcn_roll {

struct ObserverResult {
  const char* status = "disabled";
  double prior = 0, innovation = 0, posterior = 0, disturbance = 0;
  double nominal_previous = 0;
};

// Hold the nominal acceleration evaluated with measured EPS feedback at the
// start of the interval, then correct with the roll rate at its end.
class RollEso {
public:
  explicit RollEso(double period, double bandwidth = 5.0,
                   double limit = std::numeric_limits<double>::max())
      : nominal_dt_(period), bandwidth_(bandwidth), limit_(limit) {}

  void reset() {
    left_.reset();
    pending_.clear();
    imu_ns_ = query_ns_ = -1;
  }

  ObserverResult update(double p, double measured_steer, double theta_part, double b) {
    return update(p, measured_steer, theta_part, b, nominal_dt_);
  }

  ObserverResult update(double p, double measured_steer, double theta_part, double b,
                        double elapsed) {
    return correct(p, elapsed, left_ ? left_->nominal : 0.0, theta_part + b * measured_steer);
  }

  ObserverResult update_from_imu(double p, double nominal, std::int64_t imu_ns,
                                 std::int64_t query_ns) {
    constexpr std::int64_t timeout_ns = 100000000;
    if (imu_ns < 0 || query_ns < imu_ns || query_ns - imu_ns > timeout_ns ||
        !std::isfinite(p) || !std::isfinite(nominal)) {
      reset();
      ObserverResult out;
      out.status = "invalid_observer_input";
      return out;
    }
    if (imu_ns_ < 0 || imu_ns < imu_ns_ || query_ns <= query_ns_ ||
        (imu_ns_ >= 0 && (imu_ns - imu_ns_ > timeout_ns || query_ns - query_ns_ > timeout_ns)))
      reset();
    query_ns_ = query_ns;

    ObserverResult out;
    if (!left_) {
      out = correct(p, nominal_dt_, 0.0, nominal);
    } else if (imu_ns == imu_ns_) {
      // No new gyro observation. The posterior is still at the last IMU timestamp.
      out.status = "held_imu";
      out.prior = out.posterior = left_->p;
      out.disturbance = left_->d;
    } else {
      // Integrate measured-EPS model inputs that were known during the IMU
      // interval. Inputs received after its endpoint stay queued for later.
      auto t = imu_ns_;
      double held = left_->nominal;
      double area = 0.0;
      while (!pending_.empty() && pending_.front().stamp <= imu_ns) {
        const auto sample = pending_.front();
        pending_.pop_front();
        area += held * ((sample.stamp - t) * 1e-9);
        t = sample.stamp;
        held = sample.value;
      }
      area += held * ((imu_ns - t) * 1e-9);
      const double elapsed = (imu_ns - imu_ns_) * 1e-9;
      out = correct(p, elapsed, area / elapsed, held);
    }
    if (left_) {
      imu_ns_ = imu_ns;
      const double last = pending_.empty() ? left_->nominal : pending_.back().value;
      if (nominal != last) pending_.push_back({query_ns, nominal});
    }
    return out;
  }

private:
  ObserverResult correct(double p, double elapsed, double previous_nominal, double nominal) {
    ObserverResult out;
    if (left_) {
      out.nominal_previous = previous_nominal;
      const double gain_p = -std::expm1(-2 * bandwidth_ * elapsed);
      const double gain_d = std::pow(std::expm1(-bandwidth_ * elapsed), 2) / elapsed;
      out.prior = left_->p + elapsed * (out.nominal_previous + left_->d);
      out.innovation = p - out.prior;
      out.posterior = out.prior + gain_p * out.innovation;
      out.disturbance = left_->d + gain_d * out.innovation;
      out.status = "updated";
    } else {
      out.prior = out.posterior = p;
      out.status = "initialized";
    }
    if (!(std::isfinite(out.prior) && std::isfinite(out.posterior) &&
          std::isfinite(out.disturbance) && std::isfinite(nominal))) {
      reset();
      out = {};
      out.status = "nonfinite_observer";
      return out;
    }
    out.disturbance = std::clamp(out.disturbance, -limit_, limit_);
    left_ = Left{nominal, out.posterior, out.disturbance};
    return out;
  }

  struct TimedNominal { std::int64_t stamp; double value; };
  std::deque<TimedNominal> pending_;
  std::int64_t imu_ns_ = -1, query_ns_ = -1;
  struct Left { double nominal, p, d; };
  double nominal_dt_, bandwidth_, limit_;
  std::optional<Left> left_;
};

}
