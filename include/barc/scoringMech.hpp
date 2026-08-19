#pragma once

#include "barc/intake.hpp"
#include "barc/piston.hpp"
#include "pros/motor_group.hpp"
#include "pros/motors.hpp"
#include "pros/rotation.hpp"

namespace barc {

class ScoringMech {
public:
  ScoringMech(pros::MotorGroup cascadeMotors, pros::Rotation cascadeRotation, pros::Motor intakeMotor,
              barc::Piston clawPistonPort, barc::Piston raisePistonPort);

  void moveCascade(int voltage);
  void moveIntake(int voltage);

private:
  pros::MotorGroup cascade;
  pros::Rotation cascadeRot;
  Intake intake;
  Piston clawPiston;
  Piston raisePiston;
};

} // namespace barc