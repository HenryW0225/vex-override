#pragma once

#include "barc/imu.hpp"
#include "barc/pose.hpp"
#include "barc/trackingWheel.hpp"

namespace barc {

enum OdometryType { VERTICAL_ONLY, VERTICAL_HORIZONTAL, DRIVETRAIN, DRIVETRAIN_HORIZONTAL };

class Odometry {
public:
  Odometry(TrackingWheel *tracker1, TrackingWheel *tracker2, Inertial &imu, OdometryType type);
  // drivetrain encoders for forward movement + a horizontal pod for sideways
  // movement (DRIVETRAIN_HORIZONTAL)
  Odometry(TrackingWheel *leftMotors, TrackingWheel *rightMotors, TrackingWheel *horizontal, Inertial &imu);
  Pose getPose(bool radians = false, bool standardPos = false);
  void printPose(bool radians = false);
  void setPose(Pose pose, bool radians);
  void updateVerticalOnly();
  void updateVerticalHorizontal();
  void updateDrivetrain();
  void updateDrivetrainHorizontal();
  void run();

private:
  TrackingWheel *vertical = nullptr;
  TrackingWheel *horizontal = nullptr;

  float prevVertical = 0;
  float prevHorizontal = 0;

  TrackingWheel *leftMotors = nullptr;
  TrackingWheel *rightMotors = nullptr;

  float prevLeft = 0;
  float prevRight = 0;

  Inertial &imu;

  float prevImu = 0;

  // false until the first valid IMU reading, and after an IMU dropout; the
  // update functions re-anchor the previous sensor values before integrating
  bool anchored = false;

  Pose odomPose = {0, 0, 0};

  pros::Task *trackingTask = nullptr;

  OdometryType type;
};

} // namespace barc