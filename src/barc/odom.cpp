#include "barc/odom.hpp"
#include "barc/imu.hpp"
#include "barc/util.hpp"
#include "log.hpp"
#include "pros/rtos.h"
#include "pros/rtos.hpp"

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
  float imuRaw = degToRad(reduce_negative_180_to_180(imu.get_scaled_rotation()));

  if (imuRaw == infinity()) {
    // printf("IMU not calibrated.\n");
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

  // updateUsingDistance();
  // distance.updateOdometry(getPose());

  // if (j == 100) {
  //   printf("(%f, %f, %f)\n", odomPose.x, odomPose.y, odomPose.theta);
  //   j = 0;
  // } else {
  //   j++;
  // }

  // printf("%.2f, %.2f, %.2f | %.2f, %.2f, %.2f | %.2f, %.2f, %.2f | "
  //        "%.2f, %.2f | %.2f, %.2f | %.2f, %.2f, %.2f\n",
  //        verticalRaw, horizontalRaw, imuRaw, deltaVertical, deltaHorizontal,
  //        deltaImu, prevVertical, prevHorizontal, prevImu, heading,
  //        avgHeading, localX, localY, odomPose.x, odomPose.y, odomPose.theta);
}

// int j = 0;
void Odometry::updateVerticalHorizontal() {
  // get the current sensor values
  float verticalRaw = vertical->getDistanceTraveled();
  float horizontalRaw = horizontal->getDistanceTraveled();
  float imuRaw = degToRad(reduce_negative_180_to_180(imu.get_scaled_rotation()));

  if (imuRaw == infinity()) {
    // printf("IMU not calibrated.\n");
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

  // updateUsingDistance();
  // distance.updateOdometry(getPose());

  // if (j == 100) {
  //   printf("(%f, %f, %f)\n", odomPose.x, odomPose.y, odomPose.theta);
  //   j = 0;
  // } else {
  //   j++;
  // }

  // printf("%.2f, %.2f, %.2f | %.2f, %.2f, %.2f | %.2f, %.2f, %.2f | "
  //        "%.2f, %.2f | %.2f, %.2f | %.2f, %.2f, %.2f\n",
  //        verticalRaw, horizontalRaw, imuRaw, deltaVertical, deltaHorizontal,
  //        deltaImu, prevVertical, prevHorizontal, prevImu, heading,
  //        avgHeading, localX, localY, odomPose.x, odomPose.y, odomPose.theta);
}

// int j = 0;
void Odometry::updateDrivetrain() {
  // get the current sensor values
  float leftRaw = leftMotors->getDistanceTraveled();
  float rightRaw = rightMotors->getDistanceTraveled();

  float imuRaw = degToRad(reduce_negative_180_to_180(imu.get_scaled_rotation()));

  if (imuRaw == infinity()) {
    // printf("IMU not calibrated.\n");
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

  // updateUsingDistance();
  // distance.updateOdometry(getPose());

  // if (j == 100) {
  //   printf("(%f, %f, %f)\n", odomPose.x, odomPose.y, odomPose.theta);
  //   j = 0;
  // } else {
  //   j++;
  // }

  // printf("%.2f, %.2f, %.2f | %.2f, %.2f, %.2f | %.2f, %.2f, %.2f | "
  //        "%.2f, %.2f | %.2f, %.2f | %.2f, %.2f, %.2f\n",
  //        verticalRaw, horizontalRaw, imuRaw, deltaVertical, deltaHorizontal,
  //        deltaImu, prevVertical, prevHorizontal, prevImu, heading,
  //        avgHeading, localX, localY, odomPose.x, odomPose.y, odomPose.theta);
}

void Odometry::run() {
  if (trackingTask == nullptr) {
    trackingTask = new pros::Task{[&] {
      if (type == VERTICAL_ONLY) {
        prevVertical = vertical->getDistanceTraveled();
        prevHorizontal = 0;
      } else if (type == VERTICAL_HORIZONTAL) {
        prevVertical = vertical->getDistanceTraveled();
        prevHorizontal = horizontal->getDistanceTraveled();
      } else if (type == DRIVETRAIN) {
        prevLeft = leftMotors->getDistanceTraveled();
        prevRight = rightMotors->getDistanceTraveled();
      }
      prevImu = degToRad(reduce_negative_180_to_180(imu.get_scaled_rotation()));

      pros::delay(10);
      uint32_t last = pros::c::millis();
      while (true) {
        if (type == VERTICAL_ONLY) {
          updateVerticalOnly();
        } else if (type == VERTICAL_HORIZONTAL) {
          updateVerticalHorizontal();
        } else if (type == DRIVETRAIN) {
          updateDrivetrain();
        }

        pros::c::task_delay_until(&last, 10);
      }
    }};
  }
}