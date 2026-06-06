#pragma once

#include "api.hpp"
#include "pros/adi.hpp"
#include "pros/motors.hpp"
#include "pros/rotation.hpp"

extern std::vector<float> armTargetPositions;

namespace barc {

enum ArmTargetGoal { LONG_GOAL = 0, MIDDLE_GOAL };
enum ArmTargetPosition { DOWN = 0, ABOVE_DOWN, HALF_LONG, HALF_MIDDLE, LONG, MIDDLE, DISENGAGE_PTO };
enum IntakeDirection { INTAKE = 0, OUTTAKE, OFF };

class Scorer {
public:
  Scorer(pros::Motor &motor, pros::Rotation &rotation, barc::Piston &pto);

  // arm control

  void moveArmToPosition();
  void moveIntake();

  void moveArmWithVoltage(int voltage);

  void score();
  void score(int armSpeed);

  // configuration

  ArmTargetPosition getArmTargetPosition();
  void setArmTargetPosition(ArmTargetPosition armTargetPosition);
  double getArmActualRotation();

  void setArmTargetGoal(ArmTargetGoal armTargetGoal);
  ArmTargetGoal getArmTargetGoal();

  void setArmHalfScoreEnabled(bool armHalfScoreEnabled);
  bool getArmHalfScoreEnabled();

  void setArmAutomaticControlEnabled(bool armAutomaticControlEnabled);
  bool getArmAutomaticControlEnabled();

  void setIntakeDirection(IntakeDirection intakeDirection);
  IntakeDirection getIntakeDirection();

  void setScorerVoltage(int scorerVoltage);
  int getScorerVoltage();

  void setIntakeVoltage(int intakeVoltage);
  int getIntakeVoltage();

  void setPTOEnabled(bool ptoEnabled);
  bool getPTOEnabled();

  // overrides

  void setHoodOverrideEnabled(bool hoodOverrideEnabled);
  bool getHoodOverrideEnabled();

  void setArmPositionHoldEnabled(bool armPositionHoldEnabled);
  bool getArmPositionHoldEnabled();

  // task

  void setTaskEnabled(bool taskEnabled);
  bool getTaskEnabled();

  void runTask();

private:
  // devices
  pros::Motor &motor;
  pros::Rotation &rotation;
  barc::Piston &pto;

  // configuration
  ArmTargetPosition armTargetPosition = DOWN;
  ArmTargetGoal armTargetGoal = LONG_GOAL;
  volatile bool armHalfScoreEnabled = false;
  volatile bool armAutomaticControlEnabled = false;
  volatile IntakeDirection intakeDirection = OFF;
  volatile int scorerVoltage = 127;
  volatile int intakeVoltage = 127;
  volatile bool ptoEnabled = false;

  // overrides
  volatile bool hoodOverrideEnabled = false;
  volatile bool armPositionHoldEnabled = false;

  // task
  volatile bool taskEnabled = false;
  pros::Task *task = nullptr;
};

} // namespace barc