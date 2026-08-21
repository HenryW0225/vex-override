#include "barc/odom.hpp"
#include "barc/util.hpp"
#include "log.hpp"
#include "pros/rtos.hpp"
#include <cmath>

using namespace barc;

Odometry::Odometry(TrackingWheel *tracker1, TrackingWheel *tracker2, Inertial &imu, OdometryType type)
    : imu(imu), type(type) {
  imu.set_data_rate(5);

  if (type == VERTICAL_ONLY) {
    vertical = tracker1;
    horizontal = nullptr;
    logMessage(DEBUG, "Odometry type: VERTICAL_ONLY\n");
  } else if (type == VERTICAL_HORIZONTAL) {
    vertical = tracker1;
    horizontal = tracker2;
    logMessage(DEBUG, "Odometry type: VERTICAL_HORIZONTAL\n");
  } else if (type == DRIVETRAIN) {
    leftMotors = tracker1;
    rightMotors = tracker2;
    logMessage(DEBUG, "Odometry type: DRIVETRAIN\n");
  }
}

Odometry::Odometry(TrackingWheel *leftMotors, TrackingWheel *rightMotors, TrackingWheel *horizontal, Inertial &imu)
    : imu(imu), type(DRIVETRAIN_HORIZONTAL) {
  imu.set_data_rate(5);

  this->leftMotors = leftMotors;
  this->rightMotors = rightMotors;
  this->horizontal = horizontal;
  logMessage(DEBUG, "Odometry type: DRIVETRAIN_HORIZONTAL\n");
}

Pose Odometry::getPose(bool radians, bool standardPos) {
  Pose pose = odomPose;

  if (standardPos)
    pose.theta = M_PI_2 - pose.theta;
  if (!radians)
    pose.theta = radToDeg(pose.theta);

  return pose;
}

void Odometry::printPose(bool radians) {
  Pose p = getPose(radians);
  logMessage(DEBUG, "Odometry Pose: (%.4f, %.4f, %.4f)\n", p.x, p.y, p.theta);
}

void Odometry::setPose(Pose pose, bool radians) {
  if (radians)
    odomPose = pose;
  else
    odomPose = Pose(pose.x, pose.y, degToRad(pose.theta));
}

// int j = 0;
void Odometry::updateVerticalOnly() {
  // get the current sensor values
  float verticalRaw = vertical->getDistanceTraveled();
  // difference the raw accumulated rotation; wrapping it first would corrupt
  // the delta whenever the accumulated rotation crosses +/-180
  float imuRaw = degToRad(imu.get_scaled_rotation());

  // the IMU reads infinity while disconnected or calibrating
  if (!std::isfinite(imuRaw)) {
    anchored = false;
    return;
  }

  // first update, or first reading after an IMU dropout: re-anchor instead of
  // integrating across the gap (rotation restarts after a reconnect)
  if (!anchored) {
    prevVertical = verticalRaw;
    prevImu = imuRaw;
    anchored = true;
    return;
  }

  // calculate the change in sensor values
  float deltaVertical = verticalRaw - prevVertical;
  float deltaImu = imuRaw - prevImu;

  // update the previous sensor values
  prevVertical = verticalRaw;
  prevImu = imuRaw;

  // calculate the heading of the robot
  float heading = odomPose.theta + deltaImu;
  float avgHeading = odomPose.theta + deltaImu / 2;

  // get offsets
  float verticalOffset = vertical->getOffset();

  // calculate local x and y
  float localX = 0;
  float localY = 0;

  if (deltaImu == 0) { // prevent divide by 0
    localX = 0;
    localY = deltaVertical;
  }

  else {
    localX = 0;
    localY = 2 * sin(deltaImu / 2) * (deltaVertical / deltaImu + verticalOffset);
  }

  // save previous pose
  Pose prevPose = odomPose;

  // calculate global x and y
  odomPose.x += localY * sin(avgHeading);
  odomPose.y += localY * cos(avgHeading);
  odomPose.x += localX * -cos(avgHeading);
  odomPose.y += localX * sin(avgHeading);
  odomPose.theta = heading;
}

// int j = 0;
void Odometry::updateVerticalHorizontal() {
  // get the current sensor values
  float verticalRaw = vertical->getDistanceTraveled();
  float horizontalRaw = horizontal->getDistanceTraveled();
  // difference the raw accumulated rotation; wrapping it first would corrupt
  // the delta whenever the accumulated rotation crosses +/-180
  float imuRaw = degToRad(imu.get_scaled_rotation());

  // the IMU reads infinity while disconnected or calibrating
  if (!std::isfinite(imuRaw)) {
    anchored = false;
    return;
  }

  // first update, or first reading after an IMU dropout: re-anchor instead of
  // integrating across the gap (rotation restarts after a reconnect)
  if (!anchored) {
    prevVertical = verticalRaw;
    prevHorizontal = horizontalRaw;
    prevImu = imuRaw;
    anchored = true;
    return;
  }

  // calculate the change in sensor values
  float deltaVertical = verticalRaw - prevVertical;
  float deltaHorizontal = horizontalRaw - prevHorizontal;
  float deltaImu = imuRaw - prevImu;

  // update the previous sensor values
  prevVertical = verticalRaw;
  prevHorizontal = horizontalRaw;
  prevImu = imuRaw;

  // calculate the heading of the robot
  float heading = odomPose.theta + deltaImu;
  float avgHeading = odomPose.theta + deltaImu / 2;

  // get offsets
  float verticalOffset = vertical->getOffset();
  float horizontalOffset = horizontal->getOffset();

  // calculate local x and y
  float localX = 0;
  float localY = 0;

  if (deltaImu == 0) { // prevent divide by 0
    localX = deltaHorizontal;
    localY = deltaVertical;
  }

  else {
    localX = 2 * sin(deltaImu / 2) * (deltaHorizontal / deltaImu + horizontalOffset);
    localY = 2 * sin(deltaImu / 2) * (deltaVertical / deltaImu + verticalOffset);
  }

  // save previous pose
  Pose prevPose = odomPose;

  // calculate global x and y
  odomPose.x += localY * sin(avgHeading);
  odomPose.y += localY * cos(avgHeading);
  odomPose.x += localX * -cos(avgHeading);
  odomPose.y += localX * sin(avgHeading);
  odomPose.theta = heading;
}

void Odometry::updateDrivetrain() {
  // get the current sensor values
  float leftRaw = leftMotors->getDistanceTraveled();
  float rightRaw = rightMotors->getDistanceTraveled();

  // difference the raw accumulated rotation; wrapping it first would corrupt
  // the delta whenever the accumulated rotation crosses +/-180
  float imuRaw = degToRad(imu.get_scaled_rotation());

  // the IMU reads infinity while disconnected or calibrating
  if (!std::isfinite(imuRaw)) {
    anchored = false;
    return;
  }

  // first update, or first reading after an IMU dropout: re-anchor instead of
  // integrating across the gap (rotation restarts after a reconnect)
  if (!anchored) {
    prevLeft = leftRaw;
    prevRight = rightRaw;
    prevImu = imuRaw;
    anchored = true;
    return;
  }

  // calculate the change in sensor values
  float deltaLeft = leftRaw - prevLeft;
  float deltaRight = rightRaw - prevRight;
  float deltaImu = imuRaw - prevImu;

  // update the previous sensor values
  prevLeft = leftRaw;
  prevRight = rightRaw;
  prevImu = imuRaw;

  // calculate the heading of the robot
  float heading = odomPose.theta + deltaImu;
  float avgHeading = odomPose.theta + deltaImu / 2;

  // get offsets
  float leftOffset = leftMotors->getOffset();
  float rightOffset = rightMotors->getOffset();

  // calculate local x and y
  float localY = 0;

  if (deltaImu == 0) { // prevent divide by 0
    localY = (deltaLeft + deltaRight) / 2.0;
  }

  else {
    double delta_local_y_left_in = 2 * sin(deltaImu / 2) * (deltaLeft / deltaImu + leftOffset);
    double delta_local_y_right_in = 2 * sin(deltaImu / 2) * (deltaRight / deltaImu + rightOffset);
    localY = (delta_local_y_left_in + delta_local_y_right_in) / 2.0;
  }

  // save previous pose
  Pose prevPose = odomPose;

  // calculate global x and y
  odomPose.x += localY * sin(avgHeading);
  odomPose.y += localY * cos(avgHeading);
  odomPose.theta = heading;
}

void Odometry::updateDrivetrainHorizontal() {
  // get the current sensor values
  float leftRaw = leftMotors->getDistanceTraveled();
  float rightRaw = rightMotors->getDistanceTraveled();
  float horizontalRaw = horizontal->getDistanceTraveled();

  // difference the raw accumulated rotation; wrapping it first would corrupt
  // the delta whenever the accumulated rotation crosses +/-180
  float imuRaw = degToRad(imu.get_scaled_rotation());

  // the IMU reads infinity while disconnected or calibrating
  if (!std::isfinite(imuRaw)) {
    anchored = false;
    return;
  }

  // first update, or first reading after an IMU dropout: re-anchor instead of
  // integrating across the gap (rotation restarts after a reconnect)
  if (!anchored) {
    prevLeft = leftRaw;
    prevRight = rightRaw;
    prevHorizontal = horizontalRaw;
    prevImu = imuRaw;
    anchored = true;
    return;
  }

  // calculate the change in sensor values
  float deltaLeft = leftRaw - prevLeft;
  float deltaRight = rightRaw - prevRight;
  float deltaHorizontal = horizontalRaw - prevHorizontal;
  float deltaImu = imuRaw - prevImu;

  // update the previous sensor values
  prevLeft = leftRaw;
  prevRight = rightRaw;
  prevHorizontal = horizontalRaw;
  prevImu = imuRaw;

  // calculate the heading of the robot
  float heading = odomPose.theta + deltaImu;
  float avgHeading = odomPose.theta + deltaImu / 2;

  // get offsets
  float leftOffset = leftMotors->getOffset();
  float rightOffset = rightMotors->getOffset();
  float horizontalOffset = horizontal->getOffset();

  // calculate local x and y (forward movement from the drivetrain encoders,
  // sideways movement from the horizontal pod)
  float localX = 0;
  float localY = 0;

  if (deltaImu == 0) { // prevent divide by 0
    localX = deltaHorizontal;
    localY = (deltaLeft + deltaRight) / 2.0;
  }

  else {
    double delta_local_y_left_in = 2 * sin(deltaImu / 2) * (deltaLeft / deltaImu + leftOffset);
    double delta_local_y_right_in = 2 * sin(deltaImu / 2) * (deltaRight / deltaImu + rightOffset);
    localY = (delta_local_y_left_in + delta_local_y_right_in) / 2.0;
    localX = 2 * sin(deltaImu / 2) * (deltaHorizontal / deltaImu + horizontalOffset);
  }

  // calculate global x and y
  odomPose.x += localY * sin(avgHeading);
  odomPose.y += localY * cos(avgHeading);
  odomPose.x += localX * -cos(avgHeading);
  odomPose.y += localX * sin(avgHeading);
  odomPose.theta = heading;
}

void Odometry::run() {
  if (trackingTask == nullptr) {
    trackingTask = new pros::Task{[&] {
      // the first update anchors the previous sensor values
      uint32_t last = pros::c::millis();
      while (true) {
        if (type == VERTICAL_ONLY) {
          updateVerticalOnly();
        } else if (type == VERTICAL_HORIZONTAL) {
          updateVerticalHorizontal();
        } else if (type == DRIVETRAIN) {
          updateDrivetrain();
        } else if (type == DRIVETRAIN_HORIZONTAL) {
          updateDrivetrainHorizontal();
        }

        pros::c::task_delay_until(&last, 10);
      }
    }};
  }
}