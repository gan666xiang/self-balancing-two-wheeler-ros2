#pragma once

#include <cstdint>
#include <memory>
#include <can_msgs/msg/imudata.hpp>

namespace balance_assist_controller {

class VehicleVyObserver {
public:
  VehicleVyObserver(double radius, double front_distance, double rear_distance);
  ~VehicleVyObserver();
  void imu(const can_msgs::msg::Imudata& msg, int64_t stamp, int64_t now);
  void front(double rpm, int heartbeat, int64_t stamp, int64_t now);
  void steering(double degrees, int64_t stamp, int64_t now);
  void rear(double rpm, int64_t now);
  double value(int64_t now);

private:
  struct Data;
  std::unique_ptr<Data> data_;
};

}  // namespace balance_assist_controller
