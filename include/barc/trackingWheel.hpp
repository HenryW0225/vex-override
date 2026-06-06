#pragma once

#include "pros/motor_group.hpp"
#include "pros/rotation.hpp"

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
};

} // namespace barc