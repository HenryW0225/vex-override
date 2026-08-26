#pragma once

#include "barc/intake.hpp"
#include "barc/piston.hpp"
#include "pros/motors.hpp"
#include "pros/rotation.hpp"

namespace barc {

class ScoringMech {
public:
  ScoringMech(pros::Motor cascadeMotors, pros::Motor cascadeRight, pros::Motor intakeMotor, barc::Piston clawPistonPort,
              barc::Piston raisePistonPort);

  void moveCascade(int voltage);
  void moveIntake(int voltage);

private:
  pros::Motor cascadeLeft;
  pros::Motor cascadeRight;
  Intake intake;
  Piston clawPiston;
  Piston raisePiston;
};

} // namespace barc