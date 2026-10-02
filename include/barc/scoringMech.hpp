#pragma once

#include "barc/piston.hpp"
#include "pros/motors.hpp"

namespace barc {

class ScoringMech {
public:
  ScoringMech(pros::Motor &cascadeLeft, pros::Motor &cascadeRight, pros::Motor &intakeMotor, barc::Piston &clawPiston,
              barc::Piston &raisePiston, barc::Piston &passiveRollerPiston);

  void initialize();

  void moveIntake(float voltage);

  void moveCascadeUp();
  void moveCascadeDown();
  void cascadeRest();

private:
  double cascadePosition();
  void driveCascade(int voltage);
  void holdCascade();

  pros::Motor &cascadeLeft;
  pros::Motor &cascadeRight;
  pros::Motor &intakeMotor;
  barc::Piston &clawPiston;
  barc::Piston &raisePiston;
  barc::Piston &passiveRollerPiston;

  int cascadeDownRamp = 0;
};

}; // namespace barc
