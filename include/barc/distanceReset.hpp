#pragma once
#include "barc/chassis.hpp"
#include "barc/odom.hpp"
#include "pros/distance.hpp"
#include <optional>
#include <vector>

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

  // Reads the sensor once and returns the distance in inches, or std::nullopt
  // when the reading fails the bounds/confidence/object-size checks.
  std::optional<double> getValidReading(double field_half_size);

  // Resets odometry X or Y from an already-trusted distance reading (inches).
  void resetPositionWithReading(Odometry &odometry, double sensorReading, double imu_heading, double field_half_size);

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

  // Like fullReset(), but samples each enabled sensor `samples` times, `delayMs`
  // apart, and resets from the median reading of each sensor. The median throws
  // out single noisy or outlier distance readings before touching odometry.
  void fullResetMedian(barc::Chassis &chassis, barc::Odometry &odometry, bool useFront = true, bool useLeft = true,
                       bool useRight = true, bool useBack = true, int samples = 5, int delayMs = 50);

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