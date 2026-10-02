#pragma once

#include "barc/piston.hpp"
#include "pros/motors.h"

namespace barc {

class ScoringMech {
public:
  ScoringMech(pros::Motor &cascadeLeft, pros::Motor &cascadeRight, pros::Motor &intakeMotor, barc::Piston &clawPiston,
              barc::Piston &raisePiston, barc::Piston &passiveRollerPiston);

  void moveCascade(int voltage);
  void moveIntake(int voltage);
  void setClaw(bool open);
  void setRaise(bool raised);
  void setPassiveRoller(bool extended);
};

}; // namespace barc
