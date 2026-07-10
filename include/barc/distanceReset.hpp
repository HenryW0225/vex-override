#pragma once
#include "barc/chassis.hpp"
#include "pros/distance.hpp"

namespace barc {

class DistanceSensor {
public:
  DistanceSensor(pros::Distance &sensor, double s_x, double s_y, double sensor_heading_offset = 0.0);

  pros::Distance &getSensor();
  double getOffsetX();
  double getOffsetY();
  double getSensorAngleOffset();

  void resetPosition(Odometry &odometry, double imu_heading, double field_half_size);

private:
  pros::Distance &sensor;
  double s_x;
  double s_y;
  double sensor_heading_offset;
};

class DistanceReset {
public:
  DistanceReset(barc::DistanceSensor &front, barc::DistanceSensor &back, barc::DistanceSensor &left,
                barc::DistanceSensor &right, double field_half_size);

  void resetPositionFront(barc::Chassis &chassis);
  void resetPositionBack(barc::Chassis &chassis);
  void resetPositionLeft(barc::Chassis &chassis);
  void resetPositionRight(barc::Chassis &chassis);

private:
  barc::DistanceSensor &front_sensor;
  barc::DistanceSensor &back_sensor;
  barc::DistanceSensor &left_sensor;
  barc::DistanceSensor &right_sensor;

  double field_half_size;
};
} // namespace barc