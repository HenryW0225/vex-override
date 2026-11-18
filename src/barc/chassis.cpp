#include "barc/chassis.hpp"
#include "autons.h"
#include "barc/exitCondition.hpp"
#include "barc/log.hpp"
#include "barc/odom.hpp"
#include "barc/pid.hpp"
#include "barc/stopwatch.h"
#include "barc/timer.hpp"
#include "barc/util.hpp"
#include "config.hpp"
#include "pros/rtos.hpp"
#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <mutex>
#include <optional>

using namespace barc;

static constexpr uint32_t autonTelemetryPeriodMs = 100;
static constexpr float steeringCutoff = 1.5f;

namespace {

struct DriveSideTelemetry {
  float wheelRpm = 0;
  int currentMa = 0;
  float maxTemperatureC = 0;
};

const char *movementTypeName(MovementType type) {
  switch (type) {
  case MOVE_TO_POINT:
    return "POINT";
  case TURN_TO_POINT:
    return "TURN_POINT";
  case TURN_TO_HEADING:
    return "TURN_HEADING";
  case MOVE_TO_POSE:
    return "POSE";
  case SWING_TO_HEADING:
    return "SWING";
  case MOVE_DISTANCE:
    return "DISTANCE";
  }
  return "UNKNOWN";
}

DriveSideTelemetry readDriveSide(const pros::MotorGroup &motors, float drivetrainRpm) {
  DriveSideTelemetry telemetry;
  const std::vector<double> velocities = motors.get_actual_velocity_all();
  const std::vector<std::int32_t> currents = motors.get_current_draw_all();
  const std::vector<double> temperatures = motors.get_temperature_all();
  const std::vector<pros::MotorGears> gearsets = motors.get_gearing_all();

  int velocitySamples = 0;
  const std::size_t velocityCount = std::min(velocities.size(), gearsets.size());
  for (std::size_t i = 0; i < velocityCount; ++i) {
    float cartridgeRpm = 0;
    switch (gearsets[i]) {
    case pros::MotorGears::red:
      cartridgeRpm = 100;
      break;
    case pros::MotorGears::green:
      cartridgeRpm = 200;
      break;
    case pros::MotorGears::blue:
      cartridgeRpm = 600;
      break;
    default:
      break;
    }
    if (cartridgeRpm > 0 && std::isfinite(velocities[i])) {
      telemetry.wheelRpm += velocities[i] * (drivetrainRpm / cartridgeRpm);
      ++velocitySamples;
    }
  }
  if (velocitySamples > 0)
    telemetry.wheelRpm /= velocitySamples;

  for (const std::int32_t current : currents) {
    if (current >= 0 && current < 100000)
      telemetry.currentMa += current;
  }

  for (const double temperature : temperatures) {
    if (std::isfinite(temperature) && temperature > telemetry.maxTemperatureC)
      telemetry.maxTemperatureC = temperature;
  }

  return telemetry;
}

} // namespace

Chassis::Chassis(pros::MotorGroup &leftMotors, pros::MotorGroup &rightMotors, float trackWidth, float wheelDiameter,
                 float rpm, Odometry &odometry, const std::initializer_list<DynamicPID> lateralPIDList,
                 const std::initializer_list<DynamicPID> lateralPIDListBackward,
                 const std::initializer_list<DynamicPID> angularPIDList, PID &curvePID, PID &swingPID,
                 ExitCondition &lateralLargeExit, ExitCondition &lateralSmallExit, ExitCondition &angularVeryLargeExit,
                 ExitCondition &angularLargeExit, ExitCondition &angularSmallExit, ExitCondition &swingLargeExit,
                 ExitCondition &swingSmallExit, float slew)
    : leftMotors(leftMotors), rightMotors(rightMotors), trackWidth(trackWidth), wheelDiameter(wheelDiameter), rpm(rpm),
      odometry{odometry}, lateralPIDList(lateralPIDList), lateralPIDListBackward(lateralPIDListBackward),
      angularPIDList(angularPIDList), curvePID(curvePID), swingPID(swingPID), lateralLargeExit(lateralLargeExit),
      lateralSmallExit(lateralSmallExit), angularVeryLargeExit(angularVeryLargeExit),
      angularLargeExit(angularLargeExit), angularSmallExit(angularSmallExit), swingLargeExit(swingLargeExit),
      swingSmallExit(swingSmallExit), slew(slew) {};

Odometry &Chassis::getOdometry() { return odometry; }

void Chassis::setMovementsEnabled(bool enabled) {
  movementsEnabled.store(enabled);
  logMessage(DEBUG, "[chassis] movements %s\n", enabled ? "enabled" : "disabled");
}

Chassis &Chassis::moveToPose(float x, float y, float theta, Movement movement) {
  movement.type = MOVE_TO_POSE;
  movement.x = x;
  movement.y = y;
  movement.theta = theta;
  return queue(movement);
}

Chassis &Chassis::moveDistance(float distance, Movement movement) {
  Pose pose = odometry.getPose();

  movement.distance = distance;

  return moveDistance(distance, movement, pose.x, pose.y, pose.theta);
}

Chassis &Chassis::moveDistance(float distance, Movement movement, float startX, float startY) {
  movement.distance = distance;
  return moveDistance(distance, movement, startX, startY, odometry.getPose().theta);
}

Chassis &Chassis::moveDistance(float distance, Movement movement, float startX, float startY, float startTheta) {
  movement.type = MOVE_DISTANCE;
  movement.distance = std::fabs(distance);
  const float travel = movement.forwards ? movement.distance : -movement.distance;
  movement.x = startX + travel * sin(degToRad(startTheta));
  movement.y = startY + travel * cos(degToRad(startTheta));

  return queue(movement);
}

Chassis &Chassis::moveToPoint(float x, float y, Movement movement) {
  movement.type = MOVE_TO_POINT;
  movement.x = x;
  movement.y = y;
  return queue(movement);
}

Chassis &Chassis::turnToPoint(float x, float y, Movement movement) {
  movement.type = TURN_TO_POINT;
  movement.x = x;
  movement.y = y;
  return queue(movement);
}

Chassis &Chassis::turnToHeading(float theta, Movement movement) {
  movement.type = TURN_TO_HEADING;
  movement.theta = theta;
  return queue(movement);
}

Chassis &Chassis::swingToHeading(float theta, Movement movement) {
  movement.type = SWING_TO_HEADING;
  movement.theta = theta;
  return queue(movement);
}

Chassis &Chassis::queue(MovementType type, Movement movement) {
  movement.type = type;
  return queue(movement);
}

Chassis &Chassis::queue(Movement movement) {
  movementsEnabled.store(true);

  movement.queueId = lastQueuedMovementId.fetch_add(1) + 1;
  {
    std::lock_guard<pros::Mutex> lock(movementsMutex);
    movements.push(movement);
  }

  logMessage(DEBUG, "[chassis] queued movement type %d (id %u)\n", movement.type, movement.queueId);
  return *this;
}

void Chassis::waitUntilDone() {
  const std::uint32_t targetMovementId = lastQueuedMovementId.load();

  uint32_t last = pros::c::millis();
  uint32_t lastTelemetry = last;
  while (lastCompletedMovementId.load() < targetMovementId) {
    const uint32_t now = pros::c::millis();
    if (now - lastTelemetry >= autonTelemetryPeriodMs) {
      const Pose pose = odometry.getPose();
      const DriveSideTelemetry left = readDriveSide(leftMotors, rpm);
      const DriveSideTelemetry right = readDriveSide(rightMotors, rpm);
      logMessage(TELEMETRY,
                 "AUTON_SAMPLE,id=%u,t_ms=%u,x=%.3f,y=%.3f,theta=%.3f,left_rpm=%.1f,right_rpm=%.1f,"
                 "left_mA=%d,right_mA=%d,battery_mV=%d\n",
                 targetMovementId, overallStopwatch.get(), pose.x, pose.y, pose.theta, left.wheelRpm, right.wheelRpm,
                 left.currentMa, right.currentMa, pros::battery::get_voltage());
      lastTelemetry = now;
    }
    pros::c::task_delay_until(&last, 10);
  }

  logMessage(DEBUG, "[chassis] movement has been completed\n");
}

float Chassis::getDistanceTraveled() { return distanceTraveled.load(); }

void Chassis::waitUntilDistance(float distance) {
  const std::uint32_t targetMovementId = lastQueuedMovementId.load();
  if (lastCompletedMovementId.load() >= targetMovementId)
    return;

  uint32_t last = pros::c::millis();
  while (distanceTraveled.load() < distance && lastCompletedMovementId.load() < targetMovementId) {
    pros::c::task_delay_until(&last, 10);
  }

  logMessage(DEBUG, "[chassis] movement has traveled %f units\n", distance);
}

void Chassis::stop() { move(0); }

void Chassis::move(int voltage) { move(voltage, voltage); }

void Chassis::move(int leftVoltage, int rightVoltage) {
  movementsEnabled.store(false);
  leftMotors.move(leftVoltage);
  rightMotors.move(rightVoltage);
  // logMessage(TRACE, "Moving drivetrain at voltage %d, %d\n", leftVoltage, rightVoltage);
}

void Chassis::setBrakeMode(pros::motor_brake_mode_e brakeMode) {
  leftMotors.set_brake_mode_all(brakeMode);
  rightMotors.set_brake_mode_all(brakeMode);
}

void Chassis::runMovement(Movement movement) {
  const int id = static_cast<int>(movement.queueId);
  Stopwatch movementWatch{"movement"};
  logMessage(DEBUG, "Movement %d running (id %d).\n", movement.type, id);

  const bool matchAuton = isMatchAuton(autonType);
  if (matchAuton && color == BLUE && movement.type != MOVE_DISTANCE) {
    // Red and Blue match paths are the same after a 180-degree field rotation.
    movement.x = -movement.x;
    movement.y = -movement.y;
    movement.theta = std::fmod(movement.theta + 180.0f, 360.0f);
  }

  const Pose startPose = odometry.getPose();
  logMessage(TELEMETRY,
             "AUTON_MOVE_START,id=%d,t_ms=%u,type=%s,start_x=%.3f,start_y=%.3f,start_theta=%.3f,"
             "target_x=%.3f,target_y=%.3f,target_theta=%.3f\n",
             id, overallStopwatch.get(), movementTypeName(movement.type), startPose.x, startPose.y, startPose.theta,
             movement.x, movement.y, movement.theta);
  logMessage(TELEMETRY,
             "AUTON_MOVE_CONFIG,id=%d,forwards=%d,volt_max=%.1f,volt_min=%.1f,exit_range=%.3f,"
             "angular_correction=%d,timeout_ms=%d\n",
             id, movement.forwards ? 1 : 0, movement.voltMax, movement.voltMin, movement.exitRange,
             movement.angularCorrection ? 1 : 0, movement.timeout);

  choosePID(movement);

  switch (movement.type) {
  case MOVE_TO_POINT:
    moveToPointInternal(movement);
    break;
  case TURN_TO_POINT:
    turnToPointInternal(movement);
    break;
  case TURN_TO_HEADING:
    turnToHeadingInternal(movement);
    break;
  case MOVE_TO_POSE:
    moveToPoseInternal(movement);
    break;
  case SWING_TO_HEADING:
    swingToHeadingInternal(movement);
    break;
  case MOVE_DISTANCE:
    moveToPointInternal(movement);
    break;
  }

  leftMotors.move(0);
  rightMotors.move(0);

  const uint32_t durationMs = movementWatch.get();
  const Pose finalPose = odometry.getPose();
  const float positionError =
      movement.type == MOVE_TO_POINT || movement.type == MOVE_TO_POSE || movement.type == MOVE_DISTANCE
          ? std::hypot(movement.x - finalPose.x, movement.y - finalPose.y)
          : NAN;
  float headingError = NAN;
  if (movement.type == TURN_TO_HEADING || movement.type == SWING_TO_HEADING || movement.type == MOVE_TO_POSE) {
    headingError = std::fabs(angleError(movement.theta, finalPose.theta, false));
  } else if (movement.type == TURN_TO_POINT) {
    const float targetHeading = radToDeg(M_PI_2 - std::atan2(movement.y - finalPose.y, movement.x - finalPose.x));
    const float robotHeading = movement.forwards ? finalPose.theta : finalPose.theta - 180;
    headingError = std::fabs(angleError(targetHeading, robotHeading, false));
  }
  const char *exit = !movementsEnabled.load()                                     ? "INTERRUPTED"
                     : durationMs + 10 >= static_cast<uint32_t>(movement.timeout) ? "TIME_LIMIT"
                                                                                  : "CONTROLLER_EXIT";
  const DriveSideTelemetry left = readDriveSide(leftMotors, rpm);
  const DriveSideTelemetry right = readDriveSide(rightMotors, rpm);

  logMessage(TELEMETRY,
             "AUTON_MOVE_END,id=%d,t_ms=%u,duration_ms=%u,exit=%s,x=%.3f,y=%.3f,theta=%.3f,"
             "position_error=%.3f,heading_error=%.3f,distance=%.3f,battery_mV=%d\n",
             id, overallStopwatch.get(), durationMs, exit, finalPose.x, finalPose.y, finalPose.theta, positionError,
             headingError, distanceTraveled.load(), pros::battery::get_voltage());
  logMessage(TELEMETRY,
             "AUTON_DRIVE_END,id=%d,left_rpm=%.1f,right_rpm=%.1f,left_mA=%d,right_mA=%d,"
             "left_temp_C=%.1f,right_temp_C=%.1f\n",
             id, left.wheelRpm, right.wheelRpm, left.currentMa, right.currentMa, left.maxTemperatureC,
             right.maxTemperatureC);
  logMessage(DEBUG, "Movement id %d time: %.3lf seconds.\n", id, (movementWatch.get() / 1000.0));
  logMessage(DEBUG, "Movement id %d overall time: %.3lf seconds.\n", id, (overallStopwatch.get() / 1000.0));
}

void Chassis::run() {
  if (movementsTask == nullptr) {
    movementsTask = new pros::Task{[&] {
      uint32_t last = pros::c::millis();
      while (true) {
        std::optional<Movement> nextMovement;
        if (movementsEnabled.load()) {
          std::lock_guard<pros::Mutex> lock(movementsMutex);
          if (!movements.empty()) {
            nextMovement = movements.front();
          }
        }

        if (nextMovement.has_value()) {
          logMessage(DEBUG, "Starting to run movement type %d (id %u)\n", nextMovement->type, nextMovement->queueId);
          runMovement(*nextMovement);

          distanceTraveled.store(0);
          {
            std::lock_guard<pros::Mutex> lock(movementsMutex);
            if (!movements.empty() && movements.front().queueId == nextMovement->queueId) {
              movements.pop();
            }
          }
          lastCompletedMovementId.store(nextMovement->queueId);
        }

        pros::c::task_delay_until(&last, 10);
      }
    }};
  }
}

void Chassis::moveToPoseInternal(Movement movement) {
  // reset PIDs and exit conditions
  movement.lateralPID->reset();
  lateralLargeExit.reset();
  lateralSmallExit.reset();
  movement.curvePID->reset();
  angularLargeExit.reset();
  angularSmallExit.reset();

  // calculate target pose in standard form
  Pose target(movement.x, movement.y, M_PI_2 - degToRad(movement.theta));
  if (!movement.forwards)
    target.theta = fmod(target.theta + M_PI, 2 * M_PI); // backwards movement

  // initialize vars used between iterations
  Pose lastPose = odometry.getPose();
  distanceTraveled.store(0);
  Timer timer(movement.timeout);
  bool close = false;
  bool lateralSettled = false;
  bool prevSameSide = false;
  float prevLateralOut = 0; // previous lateral power

  logMessage(DEBUG, "Starting movement to %f, %f, %f\n", movement.x, movement.y, movement.theta);

  // main loop
  while (!timer.isDone() && ((!lateralSettled) || !close) && movementsEnabled.load()) {
    // update position
    const Pose pose = odometry.getPose(true, true);

    // update distance traveled
    distanceTraveled.store(distanceTraveled.load() + pose.distance(lastPose));
    lastPose = pose;

    // calculate distance to the target point
    const float distTarget = pose.distance(target);

    // check if the robot is close enough to the target to start settling
    if (distTarget < 7.5 && close == false) {
      close = true;
      movement.voltMax = fmax(fabs(prevLateralOut), 60);
    }

    // check if the lateral controller has settled
    if (lateralLargeExit.getExit() && lateralSmallExit.getExit())
      lateralSettled = true;

    // calculate the carrot point
    Pose carrot = target - Pose(cos(target.theta), sin(target.theta)) * movement.lead * distTarget;
    if (close)
      carrot = target; // settling behavior

    // calculate if the robot is on the same side as the carrot point
    const bool robotSide =
        (pose.y - target.y) * -sin(target.theta) <= (pose.x - target.x) * cos(target.theta) + movement.exitRange;
    const bool carrotSide =
        (carrot.y - target.y) * -sin(target.theta) <= (carrot.x - target.x) * cos(target.theta) + movement.exitRange;
    const bool sameSide = robotSide == carrotSide;
    // exit if close
    if (!sameSide && prevSameSide && close && movement.voltMin != 0)
      break;
    prevSameSide = sameSide;

    // calculate error
    const float adjustedRobotTheta = movement.forwards ? pose.theta : pose.theta + M_PI;
    const float angularError =
        close ? angleError(adjustedRobotTheta, target.theta) : angleError(adjustedRobotTheta, pose.angle(carrot));
    float lateralError = pose.distance(carrot);
    // only use cos when settling
    // otherwise just multiply by the sign of cos
    // maxSlipSpeed takes care of lateralOut
    if (close)
      lateralError *= cos(angleError(pose.theta, pose.angle(carrot)));
    else
      lateralError *= sgn(cos(angleError(pose.theta, pose.angle(carrot))));

    // update exit conditions
    lateralSmallExit.update(lateralError);
    lateralLargeExit.update(lateralError);
    angularSmallExit.update(radToDeg(angularError));
    angularLargeExit.update(radToDeg(angularError));

    // get output from PIDs
    float lateralOut = movement.lateralPID->update(lateralError);
    float curveOut = movement.curvePID->update(radToDeg(angularError));

    // apply restrictions on angular speed
    curveOut = std::clamp(curveOut, -movement.voltMax, movement.voltMax);

    // apply restrictions on lateral speed
    lateralOut = std::clamp(lateralOut, -movement.voltMax, movement.voltMax);

    // constrain lateral output by max accel
    if (!close)
      lateralOut = slewValue(lateralOut, prevLateralOut, slew);

    // constrain lateral output by the max speed it can travel at without
    // slipping
    const float radius = 1 / fabs(getCurvature(pose, carrot));
    const float maxSlipSpeed(sqrt(8 /* horizontal drift = 8 based on documentation */ * radius * 9.8));
    lateralOut = std::clamp(lateralOut, -maxSlipSpeed, maxSlipSpeed);
    // prioritize angular movement over lateral movement
    const float overturn = fabs(curveOut) + fabs(lateralOut) - movement.voltMax;
    if (overturn > 0)
      lateralOut -= lateralOut > 0 ? overturn : -overturn;

    // prevent moving in the wrong direction
    if (movement.forwards && !close)
      lateralOut = std::fmax(lateralOut, 0);
    else if (!movement.forwards && !close)
      lateralOut = std::fmin(lateralOut, 0);

    // constrain lateral output by the minimum speed
    if (movement.forwards && lateralOut < fabs(movement.voltMin) && lateralOut > 0)
      lateralOut = fabs(movement.voltMin);
    if (!movement.forwards && -lateralOut < fabs(movement.voltMin) && lateralOut < 0)
      lateralOut = -fabs(movement.voltMin);

    prevLateralOut = lateralOut;

    // ratio the speeds to respect the max speed
    float leftPower = lateralOut + curveOut;
    float rightPower = lateralOut - curveOut;
    const float ratio = std::max(std::fabs(leftPower), std::fabs(rightPower)) / movement.voltMax;
    if (ratio > 1) {
      leftPower /= ratio;
      rightPower /= ratio;
    }

    // move the drivetrain
    leftMotors.move(leftPower);
    rightMotors.move(rightPower);

    // delay to save resources
    pros::delay(10);
  }

  Pose currentPose = odometry.getPose();
  logMessage(DEBUG, "Finished movement to %f, %f, %f\n", movement.x, movement.y, movement.theta);
  logMessage(DEBUG, "Actual location: %f, %f, %f\n", currentPose.x, currentPose.y, currentPose.theta);
}

void Chassis::moveToPointInternal(Movement movement) {
  // Only Drive Test records samples; print after stopping so serial output cannot disturb the PID loop.
  struct DriveSample {
    uint32_t ms;
    float x, y, theta, lateralError, angularError, lateralPid, angularPid, left, right;
  };
  static DriveSample samples[400]; // static storage keeps the movement task's stack small
  unsigned sampleCount = 0;
  const bool capture = autonType == DRIVE_TEST && currentLevel >= TELEMETRY;
  const bool holdHeading = movement.type == MOVE_DISTANCE;
  ExitCondition headingHoldExit{1, 100};
  std::optional<float> previousHeadingError;
  uint32_t previousHeadingTime = 0;

  // reset PIDs and exit conditions
  movement.lateralPID->reset();
  lateralLargeExit.reset();
  lateralSmallExit.reset();
  movement.curvePID->reset();

  // initialize vars used between iterations
  Pose lastPose = odometry.getPose();
  distanceTraveled.store(0);
  Timer timer(movement.timeout);
  bool close = false;
  float prevLateralOut = 0; // previous lateral power
  float prevAngularOut = 0; // previous angular power
  std::optional<bool> prevSide = std::nullopt;
  std::optional<float> settleHeading;

  // calculate target pose in standard form
  Pose target(movement.x, movement.y);
  target.theta = lastPose.angle(target);

  logMessage(DEBUG, "Starting movement to %f, %f\n", movement.x, movement.y);

  // main loop
  while (!timer.isDone() &&
         ((!lateralSmallExit.getExit() && !lateralLargeExit.getExit()) || !close ||
          (holdHeading && movement.angularCorrection && !headingHoldExit.getExit())) &&
         movementsEnabled.load()) {
    // update position
    const Pose pose = odometry.getPose(true, true);

    // update distance traveled
    distanceTraveled.store(distanceTraveled.load() + pose.distance(lastPose));
    lastPose = pose;

    // calculate distance to the target point
    const float distTarget = pose.distance(target);

    // check if the robot is close enough to the target to start settling
    if (distTarget < 7.5 && close == false) {
      close = true;
      movement.voltMax = fmax(fabs(prevLateralOut), 60);
    }

    // motion chaining
    const bool side =
        (pose.y - target.y) * -sin(target.theta) <= (pose.x - target.x) * cos(target.theta) + movement.exitRange;
    if (prevSide == std::nullopt)
      prevSide = side;
    const bool sameSide = side == prevSide;
    // exit if close
    if (!sameSide && movement.voltMin != 0)
      break;
    prevSide = side;

    // calculate error
    const float adjustedRobotTheta = movement.forwards ? pose.theta : pose.theta + M_PI;
    // Keep the final approach bearing stable as the robot reaches or passes the point.
    if (!holdHeading && !settleHeading && distTarget < 4)
      settleHeading = pose.angle(target);
    // A distance move follows its starting heading, including while braking near the endpoint.
    float angularError =
        angleError(adjustedRobotTheta, holdHeading ? target.theta : settleHeading.value_or(pose.angle(target)));
    if (close) {
      if (angularError > M_PI_2)
        angularError -= M_PI;
      else if (angularError < -M_PI_2)
        angularError += M_PI;
    }
    float lateralError = pose.distance(target) * cos(angleError(pose.theta, pose.angle(target)));

    if (holdHeading && movement.angularCorrection) {
      const uint32_t now = timer.getTimePassed();
      const float yawRate = previousHeadingError ? fabs(radToDeg(angleError(angularError, *previousHeadingError))) *
                                                       1000 / std::max<uint32_t>(1, now - previousHeadingTime)
                                                 : 0;
      if (fabs(radToDeg(angularError)) > 1 || yawRate > 5)
        headingHoldExit.reset();
      else
        headingHoldExit.update(0);
      previousHeadingError = angularError;
      previousHeadingTime = now;
    }

    // Point moves must be near the target, including error across the robot's heading.
    const float settleError = !holdHeading ? distTarget : lateralError;
    lateralSmallExit.update(settleError);
    lateralLargeExit.update(settleError);

    // get output from PIDs
    float lateralOut = movement.lateralPID->update(lateralError);
    float angularOut = movement.curvePID->update(radToDeg(angularError));
    const float lateralPidOut = lateralOut, angularPidOut = angularOut;
    logMessage(TRACE, "out-%f, %f", lateralOut, angularOut);

    // stop steering just before arrival so the robot settles straight onto the point
    if (!holdHeading && distTarget < steeringCutoff)
      angularOut = 0;

    // apply restrictions on angular speed
    angularOut = std::clamp(angularOut, -movement.voltMax, movement.voltMax);
    // angularOut = slewValue(angularOut, prevAngularOut, slew);

    // apply restrictions on lateral speed
    lateralOut = std::clamp(lateralOut, -movement.voltMax, movement.voltMax);
    // constrain lateral output by max accel
    // but not for decelerating, since that would interfere with settling
    if (!close)
      lateralOut = slewValue(lateralOut, prevLateralOut, slew);

    // prevent moving in the wrong direction
    if (movement.forwards && !close)
      lateralOut = std::fmax(lateralOut, 0);
    else if (!movement.forwards && !close)
      lateralOut = std::fmin(lateralOut, 0);

    // constrain lateral output by the minimum speed
    if (close) {
      if (lateralOut != 0 && fabs(lateralOut) < fabs(movement.voltMin))
        lateralOut = sgn(lateralOut) * fabs(movement.voltMin);
    } else {
      if (movement.forwards && lateralOut < fabs(movement.voltMin) && lateralOut > 0)
        lateralOut = fabs(movement.voltMin);
      if (!movement.forwards && -lateralOut < fabs(movement.voltMin) && lateralOut < 0)
        lateralOut = -fabs(movement.voltMin);
    }

    // update previous output
    prevAngularOut = angularOut;
    prevLateralOut = lateralOut;

    if (!movement.angularCorrection) {
      angularOut = 0;
    }

    // Near a point, keep steering from overpowering translation.
    if (close && !holdHeading)
      angularOut = std::clamp(angularOut, -std::fabs(lateralOut), std::fabs(lateralOut));

    // ratio the speeds to respect the max speed
    float leftPower = lateralOut + angularOut;
    float rightPower = lateralOut - angularOut;
    const float ratio = std::max(std::fabs(leftPower), std::fabs(rightPower)) / movement.voltMax;
    if (ratio > 1) {
      leftPower /= ratio;
      rightPower /= ratio;
    }

    logMessage(TRACE, "tar {%.2f, %.2f}, cur {%.2f, %.2f, %.2f}, %.2f, {%.1f, %.1f}, %d\n", movement.x, movement.y,
               pose.x, pose.y, pose.theta, distTarget, leftPower, rightPower, timer.getTimePassed());

    // if (fabs(leftPower) < 1.5 && fabs(rightPower) < 1.5)
    //   break;

    // move the drivetrain
    leftMotors.move(leftPower);
    rightMotors.move(rightPower);
    if (capture && sampleCount < 400) {
      samples[sampleCount++] = {timer.getTimePassed(),
                                pose.x,
                                pose.y,
                                radToDeg(M_PI_2 - pose.theta),
                                lateralError,
                                radToDeg(angularError),
                                lateralPidOut,
                                angularPidOut,
                                leftPower,
                                rightPower};
      if (sampleCount % 10 == 1)
        logMessage(TELEMETRY, "DRIVE_HEADING,id=%u,t_ms=%u,y=%.3f,theta=%.3f,left_cmd=%.2f,right_cmd=%.2f\n",
                   movement.queueId, timer.getTimePassed(), pose.y, radToDeg(M_PI_2 - pose.theta), leftPower,
                   rightPower);
    }

    // delay to save resources
    pros::delay(10);
  }

  if (capture) {
    leftMotors.move(0);
    rightMotors.move(0);
    logMessage(TELEMETRY, "DRIVE_END,id=%u,movement_ms=%u,samples=%u,truncated=%d,battery_mV=%d\n", movement.queueId,
               timer.getTimePassed(), sampleCount, sampleCount == 400, pros::battery::get_voltage());
    for (int i = 0; i <= 3; ++i) {
      const Pose settledPose = odometry.getPose();
      logMessage(TELEMETRY, "DRIVE_SETTLE,id=%u,t_ms=%u,x=%.3f,y=%.3f,theta=%.3f\n", movement.queueId,
                 timer.getTimePassed(), settledPose.x, settledPose.y, settledPose.theta);
      if (i < 3)
        pros::delay(100);
    }
    logMessage(
        TELEMETRY,
        "DRIVE_HEADER,id,t_ms,x,y,theta,lateral_error,angular_error,lateral_pid,angular_pid,left_cmd,right_cmd\n");
    for (unsigned i = 0; i < sampleCount; ++i) {
      const auto &s = samples[i];
      logMessage(TELEMETRY, "DRIVE_SAMPLE,%u,%u,%.3f,%.3f,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%.2f\n", movement.queueId, s.ms,
                 s.x, s.y, s.theta, s.lateralError, s.angularError, s.lateralPid, s.angularPid, s.left, s.right);
      pros::delay(30); // Pace the dump for the controller's wireless terminal; motors are already stopped.
    }
  }
  logMessage(DEBUG, "Finished movement to %f, %f\n", movement.x, movement.y);
  Pose currentPose = odometry.getPose();
  logMessage(DEBUG, "Actual location: %f, %f, %f\n", currentPose.x, currentPose.y, currentPose.theta);
}

void Chassis::turnToPointInternal(Movement movement) {
  float targetTheta;
  float deltaX, deltaY, deltaTheta;
  double motorPower;
  float prevMotorPower = 0;
  float startTheta = odometry.getPose().theta;
  bool settling = false;
  std::optional<float> prevRawDeltaTheta = std::nullopt;
  std::optional<float> prevDeltaTheta = std::nullopt;
  distanceTraveled.store(0);
  Timer timer(movement.timeout);
  angularVeryLargeExit.reset();
  angularLargeExit.reset();
  angularSmallExit.reset();
  movement.angularPID->reset();

  // main loop
  bool logged = false;
  while (!timer.isDone() && !angularVeryLargeExit.getExit() && !angularLargeExit.getExit() &&
         !angularSmallExit.getExit() && movementsEnabled.load()) {
    // update variables
    Pose pose = odometry.getPose();
    pose.theta = (movement.forwards) ? fmod(pose.theta, 360) : fmod(pose.theta - 180, 360);

    // update completion vars
    distanceTraveled.store(fabs(angleError(pose.theta, startTheta, false)));

    deltaX = movement.x - pose.x;
    deltaY = movement.y - pose.y;
    targetTheta = fmod(radToDeg(M_PI_2 - atan2(deltaY, deltaX)), 360);

    // check if settling
    const float rawDeltaTheta = angleError(targetTheta, pose.theta, false);
    if (prevRawDeltaTheta == std::nullopt)
      prevRawDeltaTheta = rawDeltaTheta;
    if (sgn(rawDeltaTheta) != sgn(prevRawDeltaTheta))
      settling = true;
    prevRawDeltaTheta = rawDeltaTheta;

    // calculate deltaTheta
    if (settling)
      deltaTheta = angleError(targetTheta, pose.theta, false);
    else
      deltaTheta = angleError(targetTheta, pose.theta, false, movement.direction);
    if (prevDeltaTheta == std::nullopt)
      prevDeltaTheta = deltaTheta;

    // motion chaining
    if (movement.voltMin != 0 && fabs(deltaTheta) < movement.exitRange)
      break;
    if (movement.voltMin != 0 && sgn(deltaTheta) != sgn(prevDeltaTheta))
      break;

    // calculate the speed
    motorPower = movement.angularPID->update(deltaTheta);
    angularVeryLargeExit.update(deltaTheta);
    angularLargeExit.update(deltaTheta);
    angularSmallExit.update(deltaTheta);

    // cap the speed
    if (motorPower > movement.voltMax)
      motorPower = movement.voltMax;
    else if (motorPower < -movement.voltMax)
      motorPower = -movement.voltMax;

    if (fabs(deltaTheta) > 20)
      motorPower = slewValue(motorPower, prevMotorPower, slew);

    if (motorPower < 0 && motorPower > -movement.voltMin)
      motorPower = -movement.voltMin;
    else if (motorPower > 0 && motorPower < movement.voltMin)
      motorPower = movement.voltMin;

    prevMotorPower = motorPower;

    // move the drivetrain
    leftMotors.move(motorPower);
    rightMotors.move(-motorPower);

    if (logged == false) {
      logged = true;

      logMessage(DEBUG, "Target theta: %.4f, Current theta: %.4f, Delta theta: %.4f\n", targetTheta, pose.theta,
                 deltaTheta);
    }

    pros::delay(10);
  }

  logMessage(DEBUG, "Finished turn to point %f, %f\n", movement.x, movement.y);
  Pose pose = odometry.getPose();
  logMessage(DEBUG, "Actual location: %f, %f, %f\n", pose.x, pose.y, pose.theta);
}

void Chassis::turnToHeadingInternal(Movement movement) {
  // variables used for loop
  float targetTheta;
  float deltaTheta;

  Timer timer(movement.timeout);
  float startTheta = odometry.getPose().theta;
  std::optional<float> prevRawDeltaTheta = std::nullopt;
  std::optional<float> prevDeltaTheta = std::nullopt;

  float motorPower;
  float prevMotorPower = 0;

  bool settling = false;

  distanceTraveled.store(0);

  // reset PID & exit
  angularVeryLargeExit.reset();
  angularSmallExit.reset();
  angularLargeExit.reset();
  movement.angularPID->reset();

  bool logged = false;
  uint32_t last = pros::c::millis();
  while (!timer.isDone() && !angularVeryLargeExit.getExit() && !angularLargeExit.getExit() &&
         !angularSmallExit.getExit() && movementsEnabled.load()) {
    // update variables
    Pose pose = odometry.getPose();
    targetTheta = movement.theta;

    distanceTraveled.store(fabs(angleError(pose.theta, startTheta, false)));

    // check if settling
    const float rawDeltaTheta = angleError(targetTheta, pose.theta, false);
    if (prevRawDeltaTheta == std::nullopt)
      prevRawDeltaTheta = rawDeltaTheta;
    if (sgn(rawDeltaTheta) != sgn(prevRawDeltaTheta))
      settling = true;
    prevRawDeltaTheta = rawDeltaTheta;

    // calculate deltaTheta
    if (settling)
      deltaTheta = angleError(targetTheta, pose.theta, false);
    else
      deltaTheta = angleError(targetTheta, pose.theta, false, movement.direction);
    if (prevDeltaTheta == std::nullopt)
      prevDeltaTheta = deltaTheta;

    // motion chaining
    if ((movement.voltMin != 0 || movement.exitRange != 0) && fabs(deltaTheta) < movement.exitRange)
      break;
    if ((movement.voltMin != 0 || movement.exitRange != 0) && sgn(deltaTheta) != sgn(prevDeltaTheta))
      break;

    // calculate the speed
    motorPower = movement.angularPID->update(deltaTheta);
    angularSmallExit.update(deltaTheta);
    angularLargeExit.update(deltaTheta);
    angularVeryLargeExit.update(deltaTheta);

    // cap the speed
    if (motorPower > movement.voltMax)
      motorPower = movement.voltMax;
    else if (motorPower < -movement.voltMax)
      motorPower = -movement.voltMax;

    if (fabs(deltaTheta) > 20)
      motorPower = slewValue(motorPower, prevMotorPower, slew);

    if (motorPower < 0 && motorPower > -movement.voltMin)
      motorPower = -movement.voltMin;
    else if (motorPower > 0 && motorPower < movement.voltMin)
      motorPower = movement.voltMin;

    prevMotorPower = motorPower;
    // track the previous tick's error so the sign-flip break above detects an actual
    // crossing between consecutive ticks, not a difference from the very first error.
    prevDeltaTheta = deltaTheta;

    // move the drivetrain
    leftMotors.move(motorPower);
    rightMotors.move(-motorPower);

    logMessage(TRACE, "%.4f, %.4f, %.4f, %.2f, %d\n", targetTheta, pose.theta, deltaTheta, motorPower,
               timer.getTimePassed());

    if (logged == false) {
      logged = true;

      logMessage(DEBUG, "Target theta: %.4f, Current theta: %.4f, Delta theta: %.4f\n", targetTheta, pose.theta,
                 deltaTheta);
    }

    pros::c::task_delay_until(&last, 10);
  }

  logMessage(DEBUG, "Finished turn to heading %f\n", movement.theta);
  // pros::delay(100);
  Pose pose = odometry.getPose();
  logMessage(DEBUG, "Actual location: %f, %f, %f\n", pose.x, pose.y, pose.theta);
}

void Chassis::swingToHeadingInternal(Movement movement) {
  float targetTheta;
  float deltaTheta;
  float motorPower;
  float prevMotorPower = 0;
  float startTheta = odometry.getPose().theta;
  bool settling = false;

  std::optional<float> prevRawDeltaTheta = std::nullopt;
  std::optional<float> prevDeltaTheta = std::nullopt;

  distanceTraveled.store(0);

  Timer timer(movement.timeout);

  swingLargeExit.reset();
  swingSmallExit.reset();
  movement.swingPID->reset();

  // get original braking mode of that side of the drivetrain so we can set it back to it after this motion ends
  pros::MotorBrake brakeMode = (movement.lockedSide == DriveSide::LEFT) ? leftMotors.get_brake_mode_all().at(0)
                                                                        : rightMotors.get_brake_mode_all().at(0);
  // set brake mode of the locked side to hold
  if (movement.lockedSide == DriveSide::LEFT)
    leftMotors.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
  else
    rightMotors.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);

  logMessage(DEBUG, "Starting swing to %f\n", movement.theta);

  // main loop
  while (!timer.isDone() && !swingLargeExit.getExit() && !swingSmallExit.getExit() && movementsEnabled.load()) {
    // update variables
    Pose pose = odometry.getPose();
    pose.theta = fmod(pose.theta, 360);

    // update completion vars
    distanceTraveled.store(fabs(angleError(pose.theta, startTheta, false)));
    targetTheta = movement.theta;

    // check if settling
    const float rawDeltaTheta = angleError(targetTheta, pose.theta, false);
    if (prevRawDeltaTheta == std::nullopt)
      prevRawDeltaTheta = rawDeltaTheta;
    if (sgn(rawDeltaTheta) != sgn(prevRawDeltaTheta))
      settling = true;
    prevRawDeltaTheta = rawDeltaTheta;

    // calculate deltaTheta
    if (settling)
      deltaTheta = angleError(targetTheta, pose.theta, false);
    else
      deltaTheta = angleError(targetTheta, pose.theta, false, movement.direction);
    if (prevDeltaTheta == std::nullopt)
      prevDeltaTheta = deltaTheta;

    // motion chaining
    if (movement.voltMin != 0 && fabs(deltaTheta) < movement.exitRange)
      break;
    if (movement.voltMin != 0 && sgn(deltaTheta) != sgn(prevDeltaTheta))
      break;

    // calculate the speed
    motorPower = movement.swingPID->update(deltaTheta);
    swingLargeExit.update(deltaTheta);
    swingSmallExit.update(deltaTheta);

    // cap the speed
    if (motorPower > movement.voltMax)
      motorPower = movement.voltMax;
    else if (motorPower < -movement.voltMax)
      motorPower = -movement.voltMax;
    if (fabs(deltaTheta) > 20)
      motorPower = slewValue(motorPower, prevMotorPower, slew);
    if (motorPower < 0 && motorPower > -movement.voltMin)
      motorPower = -movement.voltMin;
    else if (motorPower > 0 && motorPower < movement.voltMin)
      motorPower = movement.voltMin;
    prevMotorPower = motorPower;

    // move the drivetrain
    if (movement.lockedSide == DriveSide::LEFT) {
      rightMotors.move(-motorPower);
      leftMotors.brake();
    } else {
      leftMotors.move(motorPower);
      rightMotors.brake();
    }

    // delay to save resources
    pros::delay(10);
  }

  // set the brake mode of the locked side of the drivetrain to its
  // original value
  if (movement.lockedSide == DriveSide::LEFT)
    leftMotors.set_brake_mode_all(brakeMode);
  else
    rightMotors.set_brake_mode_all(brakeMode);

  logMessage(DEBUG, "Finished swing to heading %f\n", movement.theta);
  Pose pose = odometry.getPose();
  logMessage(DEBUG, "Actual location: %f, %f, %f\n", pose.x, pose.y, pose.theta);
}

void Chassis::arcade(int throttle, int turn) {
  // vertical/throttle deadzone
  if (abs(throttle) < throttleDeadzone) {
    throttle = 0;
  }
  // horizontal/turn deadzone
  if (abs(turn) < turnDeadzone) {
    turn = 0;
  }

  move(throttle + turn, throttle - turn);
}

int Chassis::sqrtArcadeScale(int value) {
  if (value == 0) {
    return 0;
  }

  int sign = (value > 0) ? 1 : -1;
  double magnitude = std::abs(static_cast<double>(value));
  double scaled = std::sqrt(127.0 * magnitude);

  return sign * static_cast<int>(std::round(scaled));
}

void Chassis::sqrtArcade(int throttle, int turn) {
  int scaledThrottle = sqrtArcadeScale(throttle);
  int scaledTurn = sqrtArcadeScale(turn);

  arcade(scaledThrottle, scaledTurn);
}

void Chassis::choosePID(Movement &movement) {
  chooseLateralPID(movement);
  chooseAngularPID(movement);
  if (movement.curvePID == &placeholderPID) {
    movement.curvePID = &curvePID;
  }
  if (movement.swingPID == &placeholderPID) {
    movement.swingPID = &swingPID;
  }

  logMessage(DEBUG, "PID Lateral: %s, Angular: %s, Curve: %s\n", movement.lateralPID->toString().c_str(),
             movement.angularPID->toString().c_str(), movement.curvePID->toString().c_str());
}

void Chassis::chooseLateralPID(Movement &movement) {
  if (movement.lateralPID == &placeholderPID) {
    // backward moves use the backward list, falling back to forward if it is empty
    std::vector<DynamicPID> &list =
        (!movement.forwards && !lateralPIDListBackward.empty()) ? lateralPIDListBackward : lateralPIDList;

    movement.lateralPID = &list[0].pid; // default to the first lateral PID

    Pose target(movement.x, movement.y);
    Pose pose = odometry.getPose(true, true);

    float distToTarget = pose.distance(target);

    for (DynamicPID &dynamicPID : list) {
      if (dynamicPID.minThreshold <= distToTarget && dynamicPID.maxThreshold >= distToTarget) {
        movement.lateralPID = &dynamicPID.pid;
        break;
      }
    }
  }
}

void Chassis::chooseAngularPID(Movement &movement) {
  if (movement.angularPID == &placeholderPID) {
    movement.angularPID = &angularPIDList[0].pid; // default to the first angular PID

    float deltaTheta;
    if (movement.type == MovementType::TURN_TO_POINT) {
      // update variables
      Pose pose = odometry.getPose();
      pose.theta = (movement.forwards) ? fmod(pose.theta, 360) : fmod(pose.theta - 180, 360);

      float deltaX = movement.x - pose.x;
      float deltaY = movement.y - pose.y;
      float targetTheta = fmod(radToDeg(M_PI_2 - atan2(deltaY, deltaX)), 360);

      // calculate deltaTheta
      deltaTheta = angleError(targetTheta, pose.theta, false, movement.direction);
    } else {
      // update variables
      Pose pose = odometry.getPose();
      float targetTheta = movement.theta;

      // calculate deltaTheta
      deltaTheta = angleError(targetTheta, pose.theta, false, movement.direction);
    }

    for (DynamicPID &dynamicPID : angularPIDList) {
      // logMessage(DEBUG, "Checking dynamicPID: %f to %f against deltaTheta: %f\n", dynamicPID.minThreshold,
      //            dynamicPID.maxThreshold, std::abs(deltaTheta));
      if (dynamicPID.minThreshold <= std::abs(deltaTheta) && dynamicPID.maxThreshold >= std::abs(deltaTheta)) {
        // printf("Matched!\n");
        movement.angularPID = &dynamicPID.pid;
        break;
      }
    }
  }
}
