#pragma once

#include "barc/exitCondition.hpp"
#include "barc/odom.hpp"
#include "barc/pid.hpp"
#include "pros/motor_group.hpp"
#include "pros/rtos.hpp"
#include <atomic>
#include <cstdint>
#include <queue>
#include <vector>

namespace barc {

enum class AngularDirection {
  CW_CLOCKWISE,         /** turn clockwise */
  CCW_COUNTERCLOCKWISE, /** turn counter-clockwise */
  AUTO                  /** turn in the direction with the shortest distance to target */
};

enum class DriveSide {
  LEFT, /** lock the left side of the drivetrain */
  RIGHT /** lock the right side of the drivetrain */
};

enum MovementType { MOVE_TO_POINT = 0, TURN_TO_POINT, TURN_TO_HEADING, MOVE_TO_POSE, SWING_TO_HEADING, MOVE_DISTANCE };

// how moveToPoint steers near the target
enum class SteeringMode {
  BARC,   /** cap steering to lateral/5 inside 12 in, none inside 4 in */
  LEMLIB, /** no steering once close (7.5 in) */
  JAR     /** steer until 1.5 in out; error folded to +-90 so an overshoot backs up instead of pivoting */
};

struct Movement {
  MovementType type;
  std::uint32_t queueId = 0;

  // target position
  float x = 0;
  float y = 0;
  float theta = 0;
  float distance = 0;

  // physical movement config
  bool forwards = true;
  float voltMax = 127;
  float voltMin = 0;
  float exitRange = 0;
  float lead = 0.6;

  // direction config
  DriveSide lockedSide = DriveSide::LEFT;
  AngularDirection direction = AngularDirection::AUTO;

  // specifically used for lateral movements
  bool angularCorrection = true;
  SteeringMode steering = SteeringMode::JAR;

  // timeout
  int timeout = 3000;

  // pids
  PID *lateralPID = &placeholderPID;
  PID *angularPID = &placeholderPID;
  PID *curvePID = &placeholderPID;
  PID *swingPID = &placeholderPID;
};

class Chassis {
public:
  Chassis(pros::MotorGroup &leftMotors, pros::MotorGroup &rightMotors, float trackWidth, float wheelDiameter, float rpm,
          Odometry &odometry, const std::initializer_list<DynamicPID> lateralPIDList,
          const std::initializer_list<DynamicPID> lateralPIDListBackward,
          const std::initializer_list<DynamicPID> angularPIDList, PID &curvePID, PID &swingPID,
          ExitCondition &lateralLargeExit, ExitCondition &lateralSmallExit, ExitCondition &angularVeryLargeExit,
          ExitCondition &angularLargeExit, ExitCondition &angularSmallExit, ExitCondition &swingLargeExit,
          ExitCondition &swingSmallExit, float slew);

  Odometry &getOdometry();

  void setMovementsEnabled(bool enabled);
  Chassis &queue(MovementType type, Movement movement);
  Chassis &queue(Movement movement);
  void waitUntilDone();

  Chassis &moveToPose(float x, float y, float theta, Movement movement = {});

  Chassis &moveDistance(float distance, Movement movement = {});
  Chassis &moveDistance(float distance, Movement movement, float startX, float startY);
  Chassis &moveDistance(float distance, Movement movement, float startX, float startY, float startTheta);

  Chassis &moveToPoint(float x, float y, Movement movement = {});
  Chassis &turnToPoint(float x, float y, Movement movement = {});

  Chassis &turnToHeading(float theta, Movement movement = {});
  Chassis &swingToHeading(float theta, Movement movement = {});

  float getDistanceTraveled();
  void waitUntilDistance(float distance);

  void stop();
  void move(int voltage);
  void move(int leftVoltage, int rightVoltage);
  void setBrakeMode(pros::motor_brake_mode_e brakeMode);

  void run();

  void arcade(int throttle, int turn);

private:
  pros::MotorGroup &leftMotors;
  pros::MotorGroup &rightMotors;

  float trackWidth;
  float wheelDiameter;
  float rpm;

  Odometry &odometry;

  std::vector<DynamicPID> lateralPIDList;
  std::vector<DynamicPID> lateralPIDListBackward;
  std::vector<DynamicPID> angularPIDList;
  PID &curvePID;
  PID &swingPID;

  ExitCondition &lateralLargeExit;
  ExitCondition &lateralSmallExit;
  ExitCondition &angularVeryLargeExit;
  ExitCondition &angularLargeExit;
  ExitCondition &angularSmallExit;
  ExitCondition &swingLargeExit;
  ExitCondition &swingSmallExit;

  float slew;

  std::atomic<bool> movementsEnabled{true};
  std::queue<Movement> movements;
  pros::Mutex movementsMutex;
  pros::Task *movementsTask = nullptr;
  std::atomic<std::uint32_t> lastQueuedMovementId{0};
  std::atomic<std::uint32_t> lastCompletedMovementId{0};

  void runMovement(Movement movement);

  void moveToPoseInternal(Movement movement);
  void moveToPointInternal(Movement movement);
  void turnToPointInternal(Movement movement);
  void turnToHeadingInternal(Movement movement);
  void swingToHeadingInternal(Movement movement);

  void choosePID(Movement &movement);
  void chooseLateralPID(Movement &movement);
  void chooseAngularPID(Movement &movement);

  std::atomic<float> distanceTraveled{0};

  float throttleDeadzone = 5;
  float turnDeadzone = 15;
};

} // namespace barc
