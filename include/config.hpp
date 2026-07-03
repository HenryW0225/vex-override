#pragma once

#include "barc/chassis.hpp"
#include "barc/pid.hpp"
#include "barc/scorer.hpp"
#include "pros/ai_vision.hpp"
#include "pros/misc.hpp"
#include "pros/motor_group.hpp"
#include "pros/rotation.hpp"

extern barc::Stopwatch overallStopwatch;

extern pros::Controller controller;

extern pros::MotorGroup leftMotors;
extern pros::MotorGroup rightMotors;
extern barc::Inertial imu;

extern barc::Chassis chassis;

extern barc::PID curvePID;
extern barc::PID swingPID;

extern barc::Odometry drivetrainOdometry;

extern pros::Rotation horizontal;
extern pros::Rotation vertical;

extern barc::TrackingWheel horizontalWheel;
extern barc::TrackingWheel verticalWheel;

extern barc::Scorer scorer;

extern barc::Piston scoringPiston;
extern barc::Piston loaderPiston;
extern barc::Piston wingPiston;
extern barc::Piston hoodPiston;

extern pros::AIVision ai_sensor;