#pragma once

#include "barc/chassis.hpp"
#include "barc/odom.hpp"
#include "pros/ai_vision.hpp"

namespace barc {

class VisionSensor {
public:
  VisionSensor(pros::AIVision &sensor, double s_x, double s_y, double sensor_heading_offset = 0.0);

  pros::AIVision &getSensor();
  double getOffsetX();
  double getOffsetY();
  double getSensorAngleOffset();

private:
  pros::AIVision &sensor;
  double s_x;
  double s_y;
  double sensor_heading_offset;
};
} // namespace barc