#pragma once

#include "barc/piston.hpp"
#include "pros/motors.hpp"
#include "pros/rtos.hpp"

#include <atomic>

namespace barc {

class ScoringMech {
public:
  ScoringMech(pros::Motor &cascadeLeft, pros::Motor &cascadeRight, pros::Motor &active_toggle, pros::Motor &clawMotor,
              barc::Piston &rollerPiston);

  void initialize();

  void moveActiveToggle(float voltage);

  void moveCascadeUp();
  void moveCascadeDown();
  void driverMoveCascadeDown();
  void cascadeRest();
  void moveCascadeTo(int positions);
  void bumpCascadeUp(int degrees);

  bool atIntakePosition = false;
  bool cascadeIntakeMacroActive = false;
  void toggleCascadeIntakeMacro();

  void moveClaw(float voltage);
  bool clawStalled();
  void toggleRoller();
  void setRoller(bool rollerUp);

private:
  double cascadePosition();
  void driveCascade(int voltage);
  void holdCascade();
  void cascadeTask();

  pros::Motor &cascadeLeft;
  pros::Motor &cascadeRight;
  pros::Motor &active_toggle;
  pros::Motor &clawMotor;
  barc::Piston &rollerPiston;

  pros::Task *cascadeTaskHandle = nullptr;
  std::atomic<bool> cascadePositionMode{false};
  std::atomic<int> cascadeTarget{0};
  std::atomic<bool> cascadeBumpMode{false};
  std::atomic<int> cascadeBumpTarget{0};
  int cascadeDownRamp = 0;
};

}; // namespace barc
