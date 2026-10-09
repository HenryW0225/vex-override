#pragma once

#include "barc/piston.hpp"
#include "pros/motors.hpp"
#include "pros/rtos.hpp"

#include <atomic>

namespace barc {

class ScoringMech {
public:
  ScoringMech(pros::Motor &cascadeLeft, pros::Motor &cascadeRight, pros::Motor &intakeMotor, barc::Piston &clawPiston,
              barc::Piston &raisePiston, barc::Piston &passiveRollerPiston);

  void initialize();

  void moveIntake(float voltage);

  void moveCascadeUp();
  void moveCascadeDown();
  void driverMoveCascadeDown();
  void cascadeRest();
  void moveCascadeTo(int positions);

  bool atIntakePosition = false;
  bool cascadeIntakeMacroActive = false;
  void toggleCascadeIntakeMacro();

  void toggleClaw();
  void setClaw(bool open);
  void toggleRaise();
  void setRaise(bool raised);
  void toggleRollers();
  void setRollers(bool extended);

private:
  double cascadePosition();
  void driveCascade(int voltage);
  void holdCascade();
  void cascadeTask();

  pros::Motor &cascadeLeft;
  pros::Motor &cascadeRight;
  pros::Motor &intakeMotor;
  barc::Piston &clawPiston;
  barc::Piston &raisePiston;
  barc::Piston &passiveRollerPiston;

  pros::Task *cascadeTaskHandle = nullptr;
  std::atomic<bool> cascadePositionMode{false};
  std::atomic<int> cascadeTarget{0};
  int cascadeDownRamp = 0;
};

}; // namespace barc
