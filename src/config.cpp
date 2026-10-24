#include "config.hpp"
#include "barc/allianceColor.hpp"
#include "barc/distanceReset.hpp"
#include "barc/odom.hpp"
#include "barc/pid.hpp"
#include "barc/pose.hpp"
#include "barc/trackingWheel.hpp"
#include "barc/visionSensor.hpp"
#include "main.h"
#include "pros/distance.hpp"
#include "pros/motors.hpp"
#include <cmath>

// default alliance color (can be changed on brain)
AllianceColor color = barc::RED;

// auton program to run by default (can be changed on brain)
#if SKILLS_BUILD || SKILLS_V_BUILD
AutonType autonType = barc::SKILLS;
#else
AutonType autonType = barc::DRIVE_TEST;
#endif

pros::Controller controller(pros::E_CONTROLLER_MASTER);

// left side of drivetrain motors (negative means reversed)

#define LEFT_MOTOR_PORT_F -18
#define LEFT_MOTOR_PORT_B -19
#define LEFT_MOTOR_PORT_5W 20

pros::MotorGroup leftMotors{
    {LEFT_MOTOR_PORT_F, LEFT_MOTOR_PORT_B, LEFT_MOTOR_PORT_5W}, pros::MotorGears::blue, pros::MotorUnits::degrees};

// right side of drivetrain motors

#define RIGHT_MOTOR_PORT_F 11
#define RIGHT_MOTOR_PORT_B 12
#define RIGHT_MOTOR_PORT_5W -13

pros::MotorGroup rightMotors{
    {RIGHT_MOTOR_PORT_F, RIGHT_MOTOR_PORT_B, RIGHT_MOTOR_PORT_5W}, pros::MotorGears::blue, pros::MotorUnits::degrees};

// vertical odometry wheel port, diameter, and distance

#define VERTICAL_PORT -15
#define VERTICAL_WHEEL_DIAMETER 2
#define VERTICAL_DISTANCE -0.1875

pros::Rotation vertical{VERTICAL_PORT};
TrackingWheel verticalWheel{&vertical, VERTICAL_WHEEL_DIAMETER, VERTICAL_DISTANCE};

#define HORIZONTAL_PORT 16
#define HORIZONTAL_WHEEL_DIAMETER 2
#define HORIZONTAL_DISTANCE -2.5

pros::Rotation horizontal{HORIZONTAL_PORT};
TrackingWheel horizontalWheel{&horizontal, HORIZONTAL_WHEEL_DIAMETER, HORIZONTAL_DISTANCE};

// inertial sensor (IMU_SCALE is how much the imu reports when the robot spins 360 deg)

#define IMU_PORT 17
#define IMU_SCALE 358.515

Inertial imu{IMU_PORT, IMU_SCALE};

Odometry twoWheelOdometry{&verticalWheel, &horizontalWheel, imu, barc::OdometryType::VERTICAL_HORIZONTAL};

// PID constants

DynamicPID lateralPID_2ft_front{.pid = PID{16, 0.1, 40, 1}, .minThreshold = 0, .maxThreshold = 15};
DynamicPID lateralPID_4ft_front{.pid = PID{7.5, 0.1, 55, 1}, .minThreshold = 15, .maxThreshold = 200};
DynamicPID lateralPID_2ft_back{.pid = PID{22.5, 0.1, 45, 1}, .minThreshold = 0, .maxThreshold = 15};
DynamicPID lateralPID_4ft_back{.pid = PID{11, 0.1, 60, 1}, .minThreshold = 15, .maxThreshold = 200};

// PID{kP, kI, kD, windupRange}: integral only acts within windupRange deg of the
// target to clean up the last bit without winding up on the approach.
DynamicPID angularPID_15{.pid = PID{10, 0.1, 56, 5}, .minThreshold = 0, .maxThreshold = 23};
DynamicPID angularPID_30{.pid = PID{9.5, 0.1, 56, 5}, .minThreshold = 23, .maxThreshold = 37};
DynamicPID angularPID_45{.pid = PID{8, 0.1, 58, 5}, .minThreshold = 37, .maxThreshold = 55};
DynamicPID angularPID_60{.pid = PID{6.5, 0.1, 58, 5}, .minThreshold = 55, .maxThreshold = 75};
DynamicPID angularPID_90{.pid = PID{6, 0.3, 66, 12}, .minThreshold = 75, .maxThreshold = 110};
DynamicPID angularPID_120{.pid = PID{7, 0.1, 80, 10}, .minThreshold = 110, .maxThreshold = 140};
DynamicPID angularPID_180{.pid = PID{6, 0.1, 82, 8}, .minThreshold = 140, .maxThreshold = 360};

PID curvePID{5, 0, 50};
PID swingPID{3.0, 0, 10};

// Exit conditions - when to exit in turning movements

ExitCondition angularSmallExit{
    0.3, // small error range, in degrees was 0.3
    30,  // small error range timeout, in milliseconds
};
ExitCondition angularLargeExit{
    0.5, // large error range, in degrees was 1
    100  // large error range timeout, in milliseconds
};
ExitCondition angularVeryLargeExit{
    1.5, // large error range, in degrees was 5
    500  // large error range timeout, in milliseconds
};

// when to exit in forward/backward/curve movements

ExitCondition lateralSmallExit{0.5, 20};
ExitCondition lateralLargeExit{2, 400};

// when to exit in swing movements

ExitCondition swingSmallExit{2, 200};
ExitCondition swingLargeExit{5, 300};

// physical configuration of drivetrain

const float trackWidth = 11.4;
const float wheelDiameter = 2.75;
const float rpm = 450;
const float slew = 10;

TrackingWheel leftMotorsTracking{&leftMotors, wheelDiameter, -trackWidth / 2, rpm};
TrackingWheel rightMotorsTracking{&rightMotors, wheelDiameter, trackWidth / 2, rpm};
Odometry drivetrainOdometry{&leftMotorsTracking, &rightMotorsTracking, imu, barc::OdometryType::DRIVETRAIN};

Odometry verticalOnlyOdometry{&verticalWheel, nullptr, imu, barc::OdometryType::VERTICAL_ONLY};

Odometry horizontalDrivetrainOdometry{&leftMotorsTracking, &rightMotorsTracking, &horizontalWheel, imu};

Chassis chassis{
    leftMotors,
    rightMotors,
    trackWidth,
    wheelDiameter,
    rpm,
    twoWheelOdometry,
    {lateralPID_2ft_front, lateralPID_4ft_front},
    {lateralPID_2ft_back, lateralPID_4ft_back},
    {angularPID_15, angularPID_30, angularPID_45, angularPID_60, angularPID_90, angularPID_120, angularPID_180},
    curvePID,
    swingPID,
    lateralLargeExit,
    lateralSmallExit,
    angularVeryLargeExit,
    angularLargeExit,
    angularSmallExit,
    swingLargeExit,
    swingSmallExit,
    slew};

// scoring mechanism configuration

#define CASCADE_LEFT_PORT 10
#define CASCADE_RIGHT_PORT -9

#define INTAKE_MOTOR 8

#define CLAW_PISTON 'G'

#define RAISE_PISTON 'H'

#define ROLLER_PISTON 'F'

pros::Motor cascadeLeft{CASCADE_LEFT_PORT, pros::MotorGears::green, pros::MotorUnits::degrees};
pros::Motor cascadeRight{CASCADE_RIGHT_PORT, pros::MotorGears::green, pros::MotorUnits::degrees};

pros::Motor intakeMotor{INTAKE_MOTOR, pros::MotorGears::blue, pros::MotorUnits::degrees};

barc::Piston clawPiston{{CLAW_PISTON}};
barc::Piston raisePiston{{RAISE_PISTON}};
barc::Piston rollerPiston{{ROLLER_PISTON}};

barc::ScoringMech scoringMech{cascadeLeft, cascadeRight, intakeMotor, clawPiston, raisePiston, rollerPiston};

// distance resets

pros::Distance front_sensor{100};
pros::Distance left_sensor{100};
pros::Distance right_sensor{100};
pros::Distance back_sensor{100};

double distanceFrontOffsetX = -6.02;
double distanceFrontOffsetY = 0.850;
double distanceLeftOffsetX = -7.071;
double distanceLeftOffsetY = 0.196;
double distanceRightOffsetX = 7.071;
double distanceRightOffsetY = 0.196;
double distanceBackOffsetX = -6.02;
double distanceBackOffsetY = -3.331;

barc::DistanceSensor distanceFront{front_sensor, distanceFrontOffsetX, distanceFrontOffsetY, 0, "Front"};
barc::DistanceSensor distanceLeft{left_sensor, distanceLeftOffsetX, distanceLeftOffsetY, -90, "Left"};
barc::DistanceSensor distanceRight{right_sensor, distanceRightOffsetX, distanceRightOffsetY, 90, "Right"};
barc::DistanceSensor distanceBack{back_sensor, distanceBackOffsetX, distanceBackOffsetY, 180, "Back"};

barc::DistanceReset distanceReset{distanceFront, distanceBack, distanceLeft, distanceRight, 72};

// Vision AI sensors

// pros::AIVision ai_sensor(19);
// VisionSensor aiVisionSensor{ai_sensor, 0, 0, 0};
