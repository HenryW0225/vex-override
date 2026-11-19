#pragma once

#include "barc/piston.hpp"
#include "pros/motors.hpp"
#include "pros/rtos.hpp"

#include <atomic>

namespace barc {

class ScoringMech {
public:
  ScoringMech(pros::Motor &cascadeLeft, pros::Motor &cascadeRight, pros::Motor &activeToggle, pros::Motor &clawMotor,
              barc::Piston &passiveRollerPiston);

  void initialize();

  void moveActiveToggle(float voltage);
  void moveActiveToggleRotations(double rotations);
  // Stops toggle power on completion or timeout; returns true when near target at low RPM.
  bool waitUntilToggleDone(uint32_t timeoutMs = 1000);

  void moveCascadeUp();
  void moveCascadeDown();
  void cascadeRest();
  void moveCascadeTo(int positions);
  void bumpCascadeUp(int degrees);

  bool cascadeMacroActive = false;

  void moveClaw(float voltage);
  bool clawStalled();
  void togglePassiveRoller();
  void setPassiveRoller(bool value);

private:
  double cascadePosition();
  void driveCascade(int voltage);
  void holdCascade();
  void cascadeTask();
  void cascadeTelemetryTask();

  pros::Motor &cascadeLeft;
  pros::Motor &cascadeRight;
  pros::Motor &activeToggle;
  pros::Motor &clawMotor;
  barc::Piston &passiveRollerPiston;

  pros::Task *cascadeTaskHandle = nullptr;
  pros::Task *cascadeTelemetryTaskHandle = nullptr;
  std::atomic<int> cascadeCommandVoltage{0};
  std::atomic<bool> cascadePositionMode{false};
  std::atomic<int> cascadeTarget{0};
  std::atomic<bool> cascadeBumpMode{false};
  std::atomic<int> cascadeBumpTarget{0};
  std::atomic<uint32_t> cascadeBumpStartedAt{0};
  int cascadeDownRamp = 0;
};

}; // namespace barc
