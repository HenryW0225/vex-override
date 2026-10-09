#include "barc/scoringMech.hpp"

#include <algorithm>
#include <cmath>

namespace {

// positions
constexpr double CascadeMaxPosition = 4000;
constexpr double CascadeDriverMinPosition = 400; // fully down is 0
constexpr double CascadeIntakePosition = 625;

// constants
constexpr double CascadeTolerance = 20;

// moving up
constexpr int CascadeUpVoltage = 12000;

// moving down
constexpr int CascadeDownVoltage = 9000;
constexpr int CascadeDownRampStep = 300;

} // namespace

namespace barc {

ScoringMech::ScoringMech(pros::Motor &cascadeLeft, pros::Motor &cascadeRight, pros::Motor &intakeMotor,
                         barc::Piston &clawPiston, barc::Piston &raisePiston, barc::Piston &passiveRollerPiston)
    : cascadeLeft(cascadeLeft), cascadeRight(cascadeRight), intakeMotor(intakeMotor), clawPiston(clawPiston),
      raisePiston(raisePiston), passiveRollerPiston(passiveRollerPiston) {}

void ScoringMech::initialize() {
  cascadeLeft.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  cascadeLeft.tare_position();
  cascadeRight.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  cascadeRight.tare_position();
  intakeMotor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);

  if (cascadeTaskHandle == nullptr) {
    cascadeTaskHandle = new pros::Task([this] { cascadeTask(); });
  }
}

void ScoringMech::moveIntake(float voltage) { intakeMotor.move_voltage(voltage); }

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

void ScoringMech::toggleCascadeIntakeMacro() {
  if (atIntakePosition == false) {
    raisePiston.setValue(false);
    moveCascadeTo(CascadeIntakePosition);
    atIntakePosition = true;
  } else {
    raisePiston.setValue(true);
    moveCascadeTo(cascadePosition() + 350);
    atIntakePosition = false;
  }
}

void ScoringMech::toggleClaw() { clawPiston.toggle(); }

void ScoringMech::setClaw(bool open) { clawPiston.setValue(open); }

void ScoringMech::toggleRaise() { raisePiston.toggle(); }

void ScoringMech::setRaise(bool raised) { raisePiston.setValue(raised); }

void ScoringMech::toggleRollers() { passiveRollerPiston.toggle(); }

void ScoringMech::setRollers(bool extended) { passiveRollerPiston.setValue(extended); }

void ScoringMech::cascadeTask() {
  while (true) {
    if (cascadePositionMode) {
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
