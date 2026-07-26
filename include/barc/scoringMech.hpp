#pragma once

#include "barc/piston.hpp"
#include "pros/motors.hpp"
#include "pros/rotation.hpp"

namespace barc {

enum scoringMechTargetPosition { LOADING_POSITION, ABOUT_TO_SCORE, VERTICAL_POSITION };

class ScoringMech {
public:
  ScoringMech(pros::Motor &cascadeMotor, pros::Motor &twoBarMotor, pros::Motor &intakeMotor, pros::Motor &clawMotor,
              pros::Rotation &cascadeRotation, pros::Rotation &twoBarRotation, pros::Rotation &clawRotation,
              Piston &clawPiston);

  void moveCascade(int voltage);
  void moveTwoBar(int voltage);
  void moveIntake(int voltage);
  void moveClaw(int voltage);

  void setCascadeBrakeMode(pros::motor_brake_mode_e brakeMode);
  void setTwoBarBrakeMode(pros::motor_brake_mode_e brakeMode);
  void setIntakeBrakeMode(pros::motor_brake_mode_e brakeMode);
  void setClawBrakeMode(pros::motor_brake_mode_e brakeMode);

  void initialize();
  void calibration();

  void update();

  void setState(scoringMechTargetPosition position);

private:
  pros::Motor &cascadeMotor;
  pros::Motor &twoBarMotor;
  pros::Motor &intakeMotor;
  pros::Motor &clawMotor;

  pros::Rotation &cascadeRotation;
  pros::Rotation &twoBarRotation;
  pros::Rotation &clawRotation;

  Piston &clawPiston;

  int twoBarPosition;
  int clawPosition;
};

} // namespace barc