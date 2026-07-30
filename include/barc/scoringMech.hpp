#pragma once

#include "barc/piston.hpp"
#include "pros/motors.hpp"
#include "pros/rotation.hpp"

namespace barc {

enum scoringMechCurrentState { LOAD, SCORE, CLAMP };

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

  void openClaw();
  void closeClaw();
  void toggleClaw();

  void initialize();
  void calibration(pros::Controller &controller);
  void opcontrol(pros::Controller &controller);

  void updateStateMachine();

  void runStateMachine();

  void clawFollowTwoBar();

  void autoUpdate();

  scoringMechCurrentState currentState = LOAD;

private:
  pros::Motor &cascadeMotor;
  pros::Motor &twoBarMotor;
  pros::Motor &intakeMotor;
  pros::Motor &clawMotor;

  pros::Rotation &cascadeRotation;
  pros::Rotation &twoBarRotation;
  pros::Rotation &clawRotation;

  Piston &clawPiston;

  bool manual = true;

  bool autoCascade = false, autoTwoBar = false, autoClaw = false;

  int cascadeTargetPosition, twoBarTargetAngle, clawTargetAngle;

  int cascadeKP, twoBarKP, clawKP;

  int cascadeExitRange, twoBarExitRange, clawExitRange;

  int cascadeMinSpeed, twoBarMinSpeed, clawMinSpeed;
};

} // namespace barc