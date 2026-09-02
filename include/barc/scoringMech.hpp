#pragma once

#include "barc/intake.hpp"
#include "barc/piston.hpp"
#include "pros/motors.hpp"
#include "pros/rotation.hpp"

namespace barc {

class ScoringMech {
public:
  ScoringMech(pros::Motor cascadeLeft, pros::Motor cascadeRight, pros::Motor intakeMotor, barc::Piston clawPiston,
              barc::Piston raisePiston);

  void initialize();
  void moveIntake(int voltage);

  void moveCascadeUp();
  void moveCascadeDown();
  void stopCascade();
  void moveCascade();

  void toggleClaw();
  void toggleRaise();

  int targetCascadeVelocity = 0;
  int targetCascadeVoltage = 0;

private:
  pros::Motor cascadeLeft;
  pros::Motor cascadeRight;
  Intake intake;
  Piston clawPiston;
  Piston raisePiston;
};

} // namespace barc