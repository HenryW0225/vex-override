#pragma once

#include "barc/buildConfig.hpp"
#if CALIBRATION_BUILD
#include "barc/calibrationMode.hpp"
#endif
#include "barc/chassis.hpp"
#include "barc/distanceReset.hpp"
#include "barc/scoringMech.hpp"
#include "barc/stopwatch.h"
#include "barc/trackingWheel.hpp"
#include "barc/visionSensor.hpp"
#include "pros/misc.hpp"
#include "pros/motor_group.hpp"
#include "pros/rotation.hpp"

// Stopwatch
extern barc::Stopwatch overallStopwatch;

// Controller
extern pros::Controller controller;

// Chassis
extern pros::MotorGroup leftMotors;
extern pros::MotorGroup rightMotors;
extern barc::Inertial imu;
extern barc::Chassis chassis;

// PID
extern barc::DynamicPID lateralPID_2ft;
extern barc::DynamicPID lateralPID_4ft;
extern barc::DynamicPID angularPID_15;
extern barc::DynamicPID angularPID_30;
extern barc::DynamicPID angularPID_45;
extern barc::DynamicPID angularPID_60;
extern barc::DynamicPID angularPID_90;
extern barc::DynamicPID angularPID_120;
extern barc::PID curvePID;
extern barc::PID swingPID;


// Exit conditions
extern barc::ExitCondition angularSmallExit;
extern barc::ExitCondition angularLargeExit;
extern barc::ExitCondition angularVeryLargeExit;
extern barc::ExitCondition lateralSmallExit;
extern barc::ExitCondition lateralLargeExit;
extern barc::ExitCondition swingSmallExit;

// Tracking wheels
extern pros::Rotation vertical;
extern pros::Rotation horizontal;

extern barc::TrackingWheel verticalWheel;
extern barc::TrackingWheel horizontalWheel;

// Odometry
extern barc::Odometry drivetrainOdometry;
extern barc::Odometry verticalOnlyOdometry;
extern barc::Odometry twoWheelOdometry;
extern barc::Odometry horizontalDrivetrainOdometry;

// Scoring mechanism

extern barc::ScoringMech scoringMech;
extern barc::Piston passiveRollerPiston;

#if CALIBRATION_BUILD
extern barc::CalibrationMode calibrationMode;
#endif

// Distance resets
extern barc::DistanceSensor distanceFront;
extern barc::DistanceSensor distanceLeft;
extern barc::DistanceSensor distanceRight;
extern barc::DistanceSensor distanceBack;

extern barc::DistanceReset distanceReset;

// AI Vision sensors
// extern barc::VisionSensor aiVisionSensor;
