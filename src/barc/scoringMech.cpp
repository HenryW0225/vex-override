#include "barc/scoringMech.hpp"

#include <algorithm>
#include <cmath>

namespace {

// positions
constexpr double CascadeMaxPosition = 1500;
constexpr double CascadeDriverMinPosition = 80; // fully down is 0
constexpr double CascadeIntakePosition = 625;

// constants
constexpr double CascadeTolerance = 20;
constexpr double ClawStallRpm = 50;

// moving up
constexpr int CascadeUpVoltage = 12700;

// moving down
constexpr int CascadeDownVoltage = 9000;
constexpr int CascadeDownRampStep = 300;

} // namespace

namespace barc {

ScoringMech::ScoringMech(pros::Motor &cascadeLeft, pros::Motor &cascadeRight, pros::Motor &active_toggle,
                         pros::Motor &clawMotor, barc::Piston &rollerPiston)
    : cascadeLeft(cascadeLeft), cascadeRight(cascadeRight), active_toggle(active_toggle), clawMotor(clawMotor),
      rollerPiston(rollerPiston) {}

void ScoringMech::initialize() {
  cascadeLeft.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  cascadeLeft.tare_position();
  cascadeRight.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  cascadeRight.tare_position();
  active_toggle.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  clawMotor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);

  if (cascadeTaskHandle == nullptr) {
    cascadeTaskHandle = new pros::Task([this] { cascadeTask(); });
  }

  setRoller(true);
}

void ScoringMech::moveActiveToggle(float voltage) { active_toggle.move_voltage(voltage); }

void ScoringMech::moveClaw(float voltage) {
  if (voltage == 0) {
    clawMotor.brake();
  } else {
    clawMotor.move_voltage(voltage);
  }
}

double ScoringMech::cascadePosition() { return (cascadeLeft.get_position() + cascadeRight.get_position()) / 2.0; }

void ScoringMech::driveCascade(int voltage) {
  cascadeLeft.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
  cascadeRight.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
  cascadeLeft.move_voltage(voltage);
  cascadeRight.move_voltage(voltage);
}

void ScoringMech::holdCascade() {
  cascadeDownRamp = 0;
  cascadeLeft.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  cascadeRight.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  cascadeLeft.brake();
  cascadeRight.brake();
}

void ScoringMech::moveCascadeUp() {
  cascadePositionMode = false;
  if (cascadePosition() >= CascadeMaxPosition) {
    holdCascade();
    return;
  }
  cascadeDownRamp = 0;
  driveCascade(CascadeUpVoltage);
}

void ScoringMech::moveCascadeDown() {
  cascadePositionMode = false;
  if (cascadePosition() <= 0) {
    holdCascade();
    return;
  }
  cascadeDownRamp = std::min(cascadeDownRamp + CascadeDownRampStep, CascadeDownVoltage);
  driveCascade(-cascadeDownRamp);
}

void ScoringMech::driverMoveCascadeDown() {
  cascadePositionMode = false;
  if (cascadePosition() <= CascadeDriverMinPosition) {
    holdCascade();
    return;
  }
  cascadeDownRamp = std::min(cascadeDownRamp + CascadeDownRampStep, CascadeDownVoltage);
  driveCascade(-cascadeDownRamp);
}

void ScoringMech::cascadeRest() {
  cascadePositionMode = false;
  holdCascade();
}

void ScoringMech::moveCascadeTo(int position) {
  cascadeTarget = std::clamp(position, 0, static_cast<int>(CascadeMaxPosition));
  cascadePositionMode = true;
}

void ScoringMech::bumpCascadeUp(int degrees) {
  cascadePositionMode = false;
  cascadeBumpTarget = static_cast<int>(std::min(cascadePosition() + degrees, CascadeMaxPosition));
  cascadeIntakeMacroActive = true; // suppress manual cascade control until the bump finishes
  cascadeBumpMode = true;
}

void ScoringMech::toggleCascadeIntakeMacro() {
  if (atIntakePosition == false) {
    moveCascadeTo(CascadeIntakePosition);
    atIntakePosition = true;
  } else {
    moveCascadeTo(cascadePosition() + 350);
    atIntakePosition = false;
  }
}

bool ScoringMech::clawStalled() { return std::fabs(clawMotor.get_actual_velocity()) < ClawStallRpm; }

void ScoringMech::toggleRoller() { rollerPiston.toggle(); }

void ScoringMech::setRoller(bool rollerUp) { rollerPiston.setValue(rollerUp); }

void ScoringMech::cascadeTask() {
  while (true) {
    if (cascadeBumpMode) {
      if (cascadePosition() >= cascadeBumpTarget) {
        holdCascade();
        cascadeBumpMode = false;
        cascadeIntakeMacroActive = false;
      } else {
        cascadeDownRamp = 0;
        driveCascade(CascadeUpVoltage);
      }
    } else if (cascadePositionMode) {
      double error = cascadeTarget - cascadePosition();
      if (std::fabs(error) <= CascadeTolerance) {
        holdCascade();
        cascadeIntakeMacroActive = false;
      } else if (error > 0) {
        cascadeDownRamp = 0;
        driveCascade(CascadeUpVoltage);
      } else {
        cascadeDownRamp = std::min(cascadeDownRamp + CascadeDownRampStep, CascadeDownVoltage);
        driveCascade(-cascadeDownRamp);
      }
    }
    pros::delay(10);
  }
}

} // namespace barc
