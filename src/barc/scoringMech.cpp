#include "barc/scoringMech.hpp"

#include <algorithm>
#include <cmath>

namespace {

// positions
constexpr double CascadeMaxPosition = 1245;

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

ScoringMech::ScoringMech(pros::Motor &cascadeLeft, pros::Motor &cascadeRight, pros::Motor &activeToggle,
                         pros::Motor &clawMotor, barc::Piston &passiveRollerPiston)
    : cascadeLeft(cascadeLeft), cascadeRight(cascadeRight), activeToggle(activeToggle), clawMotor(clawMotor),
      passiveRollerPiston(passiveRollerPiston) {}

void ScoringMech::initialize() {
  cascadeLeft.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  cascadeLeft.tare_position();
  cascadeRight.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  cascadeRight.tare_position();

  activeToggle.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  clawMotor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);

  if (cascadeTaskHandle == nullptr) {
    cascadeTaskHandle = new pros::Task([this] { cascadeTask(); });
  }

  setPassiveRoller(true);
}

void ScoringMech::moveActiveToggle(float voltage) { activeToggle.move_voltage(voltage); }

void ScoringMech::moveActiveToggleRotations(double rotations) {
  activeToggle.move_relative(rotations * 360.0, 200);
}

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
    activeToggle.move_voltage(0);
    return;
  }
  cascadeDownRamp = 0;
  driveCascade(CascadeUpVoltage);
  activeToggle.move_voltage(-CascadeUpVoltage);
}

void ScoringMech::moveCascadeDown() {
  cascadePositionMode = false;
  if (cascadePosition() <= 0) {
    holdCascade();
    return;
  }
  cascadeDownRamp = std::min(cascadeDownRamp + CascadeDownRampStep, CascadeDownVoltage);
  driveCascade(-cascadeDownRamp);
  activeToggle.brake();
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
  cascadeMacroActive = true;
  cascadeBumpMode = true;
}

bool ScoringMech::clawStalled() { return std::fabs(clawMotor.get_actual_velocity()) < ClawStallRpm; }

void ScoringMech::togglePassiveRoller() { passiveRollerPiston.toggle(); }

void ScoringMech::setPassiveRoller(bool value) { passiveRollerPiston.setValue(value); }

void ScoringMech::cascadeTask() {
  while (true) {
    if (cascadeBumpMode) {
      if (cascadePosition() >= cascadeBumpTarget) {
        holdCascade();
        cascadeBumpMode = false;
        cascadeMacroActive = false;
      } else {
        cascadeDownRamp = 0;
        driveCascade(CascadeUpVoltage);
      }
    } else if (cascadePositionMode) {
      double error = cascadeTarget - cascadePosition();
      if (std::fabs(error) <= CascadeTolerance) {
        holdCascade();
        cascadeMacroActive = false;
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
