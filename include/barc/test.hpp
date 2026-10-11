#pragma once

#include "barc/chassis.hpp"
#include "barc/distanceReset.hpp"
#include "barc/imu.hpp"
#include "barc/piston.hpp"
#include "barc/trackingWheel.hpp"

namespace barc {
namespace test {

void trackDistanceOverDefinedTime(Chassis &chassis, Odometry &odometry, int voltage, int ms);
void trackDistanceDriverControl(Chassis &chassis, Odometry &odometry, pros::Controller &controller);
void odomCheck(Odometry &odometry, TrackingWheel &vertical, TrackingWheel &horizontal,
               pros::Controller &controller);
void driveSquare(Chassis &chassis, Odometry &odometry, double squareWidth);
void driveForward(Chassis &chassis, Odometry &odometry, double lengthOfMovement, int numOfTimes,
                  bool angularCorrection);
void turnToHeading(Chassis &chassis, Odometry &odometry);
void driveDistance(Chassis &chassis, Odometry &odometry);
void DanisTurnTest(Chassis &chassis, Inertial &imu);
void pistonTest(Piston &piston, pros::Controller &controller, int numberOfActuations, int breakInterval, int delayTime);
void distanceResetTest(Chassis &chassis, Odometry &odometry, DistanceReset &distanceReset,
                       pros::Controller &controller);
void poseOnPress(Chassis &chassis, Odometry &odometry, pros::Controller &controller);

} // namespace test
} // namespace barc