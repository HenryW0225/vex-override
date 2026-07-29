#pragma once

#include "barc/piston.hpp"
#include "pros/motors.hpp"
#include "pros/rotation.hpp"

namespace barc {

enum scoringMechCurrentState { MANUAL, MOVING_TO_LOAD, MOVING_TO_SCORE };

class ScoringMech {
public:
  ScoringMech(pros::Motor &cascadeMotor, pros::Motor &twoBarMotor, pros::Motor &intakeMotor, pros::Motor &clawMotor,
              pros::Rotation &cascadeRotation, pros::Rotation &twoBarRotation, pros::Rotation &clawRotation,
              Piston &clawPiston);

  void moveCascade(int velocity);
  void moveTwoBar(int velocity);
  void moveIntake(int velocity);
  void moveClaw(int velocity);

  void setCascadeBrakeMode(pros::motor_brake_mode_e brakeMode);
  void setTwoBarBrakeMode(pros::motor_brake_mode_e brakeMode);
  void setIntakeBrakeMode(pros::motor_brake_mode_e brakeMode);
  void setClawBrakeMode(pros::motor_brake_mode_e brakeMode);

  void toggleClaw();

  void initialize();
  void calibration(pros::Controller &controller);
  void opcontrol(pros::Controller &controller);

private:
  pros::Motor &cascadeMotor;
  pros::Motor &twoBarMotor;
  pros::Motor &intakeMotor;
  pros::Motor &clawMotor;

  pros::Rotation &cascadeRotation;
  pros::Rotation &twoBarRotation;
  pros::Rotation &clawRotation;

  Piston &clawPiston;

  bool manualCascade = true;
  bool manualTwoBar = true;
  bool manualClaw = true;

  int cascadeTargetPosition;
  int twoBarTargetAngle;
  int clawTargetAngle;

  scoringMechCurrentState currentState = MANUAL;
};

} // namespace barc