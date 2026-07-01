#pragma once

#include "barc/api.hpp"
#include "barc/chassis.hpp"
#include "barc/imu.hpp"
#include "barc/pid.hpp"
#include "barc/stopwatch.h"
#include "pros/adi.hpp"
#include "pros/ai_vision.hpp"
#include "pros/distance.hpp"
#include "pros/imu.hpp"
#include "pros/motor_group.hpp"

extern barc::Stopwatch overallStopwatch;

extern pros::Controller controller;

extern pros::MotorGroup leftMotors;
extern pros::MotorGroup rightMotors;
extern barc::Inertial imu;

extern barc::Chassis chassis;

extern barc::PID curvePID;
extern barc::PID swingPID;

extern barc::Odometry twoWheelOdometry;

extern pros::Rotation horizontal;
extern pros::Rotation vertical;

extern barc::TrackingWheel horizontalWheel;
extern barc::TrackingWheel verticalWheel;

extern barc::Cascade cascade;

extern barc::FourBar fourBar;

extern pros::AIVision ai_sensor;