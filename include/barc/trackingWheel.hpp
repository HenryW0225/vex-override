#pragma once

#include "pros/motor_group.hpp"
#include "pros/rotation.hpp"
#include <optional>
#include <vector>

namespace barc {

class TrackingWheel {
public:
  TrackingWheel(pros::Rotation *rotation, float diameter, float distance, float gearRatio = 1);
  TrackingWheel(pros::MotorGroup *motors, float diameter, float distance, float rpm);
  TrackingWheel();

  void reset();
  float getOffset();
  float getDistanceTraveled();

private:
  float diameter;
  float distance;
  float rpm;
  float gearRatio = 1;

  pros::Rotation *rotation = nullptr;
  pros::MotorGroup *motors = nullptr;

  // running total of measured travel, accumulated from deltas of valid
  // readings only, so a sensor dropout or reconnect (position restarts from
  // zero) freezes the value instead of corrupting it
  float totalDistance = 0;
  std::optional<float> prevRotationDistance = std::nullopt;
  std::vector<std::optional<float>> prevMotorDistances;
};

} // namespace barc