#include "vehicle_vy_observer.hpp"
#include "vy_estimator.hpp"
#include <limits>

namespace balance_assist_controller {
namespace {
constexpr double kRadiansPerDegree = 3.14159265358979323846 / 180.0;
constexpr double kRadiansPerRpm = 6.0 * kRadiansPerDegree;
constexpr double kFrontDivisor = 10.0;
constexpr int64_t kMaxWheelAgeNs = 20000000;

sensor_vy::Config geometry(double radius, double front, double rear) {
  sensor_vy::Config config;
  config.radius_front = config.radius_rear = radius;
  config.rear_center.x() = config.output_point.x() - rear;
  const Eigen::AngleAxisd caster(-config.caster, sensor_vy::V3::UnitY());
  config.steering_origin.x() = config.output_point.x() + front - (caster * config.front_offset).x();
  return config;
}
}

struct VehicleVyObserver::Data {
  explicit Data(const sensor_vy::Config& config) : estimator(config) {}
  sensor_vy::Estimator estimator;
  struct Sample {
    int64_t stamp = -1;
    double value = 0;
    bool fresh = false;
  };
  Sample front, rear, steering;
  int heartbeat = -1;
  int64_t last_front_frame = -1;
  int64_t origin = 0, last_arrival = -1;

  void clock(int64_t now) {
    if (last_arrival < 0 || now < last_arrival) {
      estimator.reset();
      front = rear = steering = {};
      heartbeat = -1;
      last_front_frame = -1;
      origin = now;  // Warm up on measurements from this clock epoch.
    }
    last_arrival = now;
  }

  double seconds(int64_t stamp) const { return (stamp - origin) * 1e-9; }

  void update(Sample& sample, double value, int64_t stamp, int64_t now) {
    if (stamp <= 0 || stamp > now || stamp <= sample.stamp || !std::isfinite(value)) return;
    sample = {stamp, value, true};
    if (!front.fresh || !rear.fresh || !steering.fresh) return;
    const auto stamps = {front.stamp, rear.stamp, steering.stamp};
    if (now - std::min(stamps) > kMaxWheelAgeNs) return;
    estimator.wheel({seconds(std::max(stamps)), front.value, rear.value, steering.value}, seconds(now));
    front.fresh = rear.fresh = steering.fresh = false;
  }
};

VehicleVyObserver::VehicleVyObserver(double radius, double front, double rear)
    : data_(std::make_unique<Data>(geometry(radius, front, rear))) {}
VehicleVyObserver::~VehicleVyObserver() = default;

void VehicleVyObserver::imu(const can_msgs::msg::Imudata& msg, int64_t stamp, int64_t now) {
  auto& d = *data_;
  d.clock(now);
  if (stamp <= 0 || stamp > now || d.seconds(stamp) < 0) return;
  d.estimator.imu({d.seconds(stamp), {msg.quat_w, msg.quat_x, msg.quat_y, msg.quat_z},
                   {msg.gyro_x, msg.gyro_y, msg.gyro_z}, {msg.accel_x, msg.accel_y, msg.accel_z}},
                  d.seconds(now));
}

void VehicleVyObserver::front(double rpm, int heartbeat, int64_t stamp, int64_t now) {
  auto& d = *data_;
  d.clock(now);
  if (stamp <= 0 || stamp > now || stamp <= d.last_front_frame) return;
  d.last_front_frame = stamp;
  const int previous = d.heartbeat;
  d.heartbeat = heartbeat;
  if (previous >= 0 && previous != heartbeat)
    d.update(d.front, rpm / kFrontDivisor * kRadiansPerRpm, stamp, now);
}

void VehicleVyObserver::steering(double degrees, int64_t stamp, int64_t now) {
  data_->clock(now);
  data_->update(data_->steering, -degrees * kRadiansPerDegree, stamp, now);
}

void VehicleVyObserver::rear(double rpm, int64_t now) {
  data_->clock(now);
  data_->update(data_->rear, rpm * kRadiansPerRpm, now, now);
}

double VehicleVyObserver::value(int64_t now) {
  data_->clock(now);
  const auto output = data_->estimator.output(data_->seconds(now));
  if (output.valid && !output.degraded && std::isfinite(output.velocity_heading.y()))
    return output.velocity_heading.y();
  return std::numeric_limits<double>::quiet_NaN();
}
}  // namespace balance_assist_controller
