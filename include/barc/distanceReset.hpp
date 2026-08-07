#pragma once
#include "barc/chassis.hpp"
#include "barc/odom.hpp"
#include "pros/distance.hpp"

namespace barc {

class DistanceSensor {
public:
  DistanceSensor(pros::Distance &sensor, double s_x, double s_y, double sensor_heading_offset = 0.0,
                 std::string name = "");

  pros::Distance &getSensor();
  double getOffsetX();
  double getOffsetY();
  double getSensorAngleOffset();

  void resetPosition(Odometry &odometry, double imu_heading, double field_half_size);
  void resetPositionTask(Odometry &odometry, double imu_heading, double field_half_size);

private:
  pros::Distance &sensor;
  double s_x;
  double s_y;
  double sensor_heading_offset;
  std::string name;
};

class DistanceReset {
public:
  DistanceReset(barc::DistanceSensor &front, barc::DistanceSensor &back, barc::DistanceSensor &left,
                barc::DistanceSensor &right, double field_half_size);

  void resetPositionFront(barc::Chassis &chassis);
  void resetPositionBack(barc::Chassis &chassis);
  void resetPositionLeft(barc::Chassis &chassis);
  void resetPositionRight(barc::Chassis &chassis);

  void resetPositionFrontTask(barc::Chassis &chassis);
  void resetPositionBackTask(barc::Chassis &chassis);
  void resetPositionLeftTask(barc::Chassis &chassis);
  void resetPositionRightTask(barc::Chassis &chassis);

  void fullReset(barc::Chassis &chassis, barc::Odometry &odometry, bool useFront = true, bool useLeft = true,
                 bool useRight = true, bool useBack = true);

  void fullResetTask(barc::Chassis &chassis, barc::Odometry &odometry);

  void run(barc::Chassis &chassis, barc::Odometry &odometry);

  pros::Task *resetTask = nullptr;

private:
  barc::DistanceSensor &front_sensor;
  barc::DistanceSensor &back_sensor;
  barc::DistanceSensor &left_sensor;
  barc::DistanceSensor &right_sensor;

  double field_half_size;
};
} // namespace barc