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
#include <cmath>

// default alliance color (can be changed on brain)
AllianceColor color = barc::RED;

// side of field to run auton (can be changed on brain)
AutonSide side = barc::LEFT;

// auton program to run by default (can be changed on brain)
AutonType autonType = barc::SKILLS;

pros::Controller controller(pros::E_CONTROLLER_MASTER);

// left side of drivetrain motors (negative means reversed)

#define LEFT_MOTOR_PORT_F -19
#define LEFT_MOTOR_PORT_B -18
#define LEFT_MOTOR_PORT_5W -20

pros::MotorGroup leftMotors{
    {LEFT_MOTOR_PORT_F, LEFT_MOTOR_PORT_B, LEFT_MOTOR_PORT_5W}, pros::MotorGears::blue, pros::MotorUnits::degrees};

// right side of drivetrain motors

#define RIGHT_MOTOR_PORT_F 9
#define RIGHT_MOTOR_PORT_B 8
#define RIGHT_MOTOR_PORT_5W 10

pros::MotorGroup rightMotors{
    {RIGHT_MOTOR_PORT_F, RIGHT_MOTOR_PORT_B, RIGHT_MOTOR_PORT_5W}, pros::MotorGears::blue, pros::MotorUnits::degrees};

// vertical odometry wheel port, diameter, and distance

#define VERTICAL_PORT 17
#define VERTICAL_WHEEL_DIAMETER 2
#define VERTICAL_DISTANCE -0.5

pros::Rotation vertical{VERTICAL_PORT};
TrackingWheel verticalWheel{&vertical, VERTICAL_WHEEL_DIAMETER, VERTICAL_DISTANCE};

// horizontal odometry wheel port, diameter, and distance

#define HORIZONTAL_PORT -100
#define HORIZONTAL_WHEEL_DIAMETER 2
#define HORIZONTAL_DISTANCE -2

pros::Rotation horizontal{HORIZONTAL_PORT};
TrackingWheel horizontalWheel{&horizontal, HORIZONTAL_WHEEL_DIAMETER, HORIZONTAL_DISTANCE};

// inertial sensor (IMU_SCALE is how much the imu reports when the robot spins 360 deg)

#define IMU_PORT 16
#define IMU_SCALE 359
// #define IMU_SCALE 360.0   // testing

Inertial imu{IMU_PORT, IMU_SCALE};

Odometry twoWheelOdometry{&verticalWheel, &horizontalWheel, imu, barc::OdometryType::VERTICAL_HORIZONTAL};

// PID constants

DynamicPID lateralPID_2ft{.pid = PID{10, 0, 60}, .minThreshold = 0, .maxThreshold = 30};
DynamicPID lateralPID_4ft{.pid = PID{7, 0, 60}, .minThreshold = 30, .maxThreshold = 200};

DynamicPID angularPID_15{.pid = PID{2.3, 0, 2.5}, .minThreshold = 0, .maxThreshold = 23};
DynamicPID angularPID_30{.pid = PID{1.43, 0, 2.0}, .minThreshold = 23, .maxThreshold = 37};
DynamicPID angularPID_45{.pid = PID{1.43, 0, 5.5}, .minThreshold = 37, .maxThreshold = 55};
DynamicPID angularPID_60{.pid = PID{1.53, 0, 7.5}, .minThreshold = 55, .maxThreshold = 75};
DynamicPID angularPID_90{.pid = PID{1.6, 0, 9.0}, .minThreshold = 75, .maxThreshold = 110};
DynamicPID angularPID_120{.pid = PID{1.75, 0, 11}, .minThreshold = 110, .maxThreshold = 140};
DynamicPID angularPID_180{.pid = PID{1.6, 0, 10.4}, .minThreshold = 140, .maxThreshold = 360};

PID curvePID{5.0, 0, 10};
PID swingPID{3.0, 0, 10};

// Exit conditions - when to exit in turning movements

ExitCondition angularSmallExit{
    0.3, // small error range, in degrees
    10,  // small error range timeout, in milliseconds
};
ExitCondition angularLargeExit{
    1, // large error range, in degrees
    50 // large error range timeout, in milliseconds
};
ExitCondition angularVeryLargeExit{
    5,  // large error range, in degrees
    250 // large error range timeout, in milliseconds
};

// when to exit in forward/backward/curve movements

ExitCondition lateralSmallExit{0.5, 300};
ExitCondition lateralLargeExit{2, 600};

// when to exit in swing movements

ExitCondition swingSmallExit{2, 200};
ExitCondition swingLargeExit{5, 300};

// physical configuration of drivetrain

const float trackWidth = 10.3125;
const float wheelDiameter = 3.25;
const float rpm = 450;
const float slew = 10;

TrackingWheel leftMotorsTracking{&leftMotors, wheelDiameter, -trackWidth / 2, rpm};
TrackingWheel rightMotorsTracking{&rightMotors, wheelDiameter, trackWidth / 2, rpm};
Odometry drivetrainOdometry{&leftMotorsTracking, &rightMotorsTracking, imu, barc::OdometryType::DRIVETRAIN};

Odometry verticalOnlyOdometry{&verticalWheel, nullptr, imu, barc::OdometryType::VERTICAL_ONLY};

Chassis chassis{
    leftMotors,
    rightMotors,
    trackWidth,
    wheelDiameter,
    rpm,
    verticalOnlyOdometry,
    {lateralPID_2ft, lateralPID_4ft},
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

#define CASCADE_MOTOR -6
#define CASCADE_ROTATION 15

pros::Motor cascadeMotor{CASCADE_MOTOR, pros::MotorGears::blue, pros::MotorUnits::degrees};
pros::Rotation cascadeRotation{CASCADE_ROTATION};

#define INTAKE_MOTOR 7

pros::Motor intakeMotor{INTAKE_MOTOR, pros::MotorGears::blue, pros::MotorUnits::degrees};

#define TWOBAR_MOTOR -13
#define TWOBAR_ROTATION 5

pros::Motor twoBarMotor{TWOBAR_MOTOR, pros::MotorGears::blue, pros::MotorUnits::degrees};
pros::Rotation twoBarRotation{TWOBAR_ROTATION};

#define CLAW_MOTOR 14
#define CLAW_ROTATION 12

pros::Motor clawMotor{CLAW_MOTOR, pros::MotorGears::blue, pros::MotorUnits::degrees};
pros::Rotation clawRotation{CLAW_ROTATION};

#define CLAW_PISTON 'A'
barc::Piston clawPiston{{CLAW_PISTON}};

ScoringMech scoringMech{cascadeMotor,    twoBarMotor,    intakeMotor,  clawMotor,
                        cascadeRotation, twoBarRotation, clawRotation, clawPiston};

// distance resets

pros::Distance front_sensor{12};
pros::Distance left_sensor{17};
pros::Distance right_sensor{7};
pros::Distance back_sensor{11};

double distanceFrontOffsetX = -3;
double distanceFrontOffsetY = 2.13;
double distanceLeftOffsetX = -6.78;
double distanceLeftOffsetY = 2.75;
double distanceRightOffsetX = 6.78;
double distanceRightOffsetY = 2.75;
double distanceBackOffsetX = -2.25;
double distanceBackOffsetY = -3.16;

barc::DistanceSensor distanceFront{front_sensor, distanceFrontOffsetX, distanceFrontOffsetY, 0, "Front"};
barc::DistanceSensor distanceLeft{left_sensor, distanceLeftOffsetX, distanceLeftOffsetY, -90, "Left"};
barc::DistanceSensor distanceRight{right_sensor, distanceRightOffsetX, distanceRightOffsetY, 90, "Right"};
barc::DistanceSensor distanceBack{back_sensor, distanceBackOffsetX, distanceBackOffsetY, 180, "Back"};

barc::DistanceReset distanceReset{distanceFront, distanceBack, distanceLeft, distanceRight, 70.25};

// Vision AI sensors

pros::AIVision ai_sensor(19);

VisionSensor aiVisionSensor{ai_sensor, 0, 0, 0};