#include "barc/scoringMech.hpp"

#include <algorithm>
#include <cmath>

namespace {
constexpr double kCascadeMaxPosition = 1400;
constexpr double kCascadeTolerance = 20;
constexpr double kCascadeBottomPosition = 10;
constexpr int kCascadeUpVoltage = 12700;
constexpr int kCascadeDownVoltage = 9500;
constexpr int kCascadeDownRampStep = 200;
} // namespace

namespace barc {

ScoringMech::ScoringMech(pros::Motor &cascadeLeft, pros::Motor &cascadeRight, pros::Motor &intakeMotor,
                         barc::Piston &clawPiston, barc::Piston &raisePiston)
    : cascadeLeft(cascadeLeft), cascadeRight(cascadeRight), intakeMotor(intakeMotor), clawPiston(clawPiston),
      raisePiston(raisePiston) {}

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
  if (cascadePosition() >= kCascadeMaxPosition) {
    holdCascade();
    return;
  }
  cascadeDownRamp = 0;
  driveCascade(kCascadeUpVoltage);
}

void ScoringMech::moveCascadeDown() {
  cascadePositionMode = false;
  if (cascadeLeft.get_position() <= kCascadeBottomPosition) {
    holdCascade();
    return;
  }
  cascadeDownRamp = std::min(cascadeDownRamp + kCascadeDownRampStep, kCascadeDownVoltage);
  driveCascade(-cascadeDownRamp);
}

void ScoringMech::cascadeRest() {
  cascadePositionMode = false;
  holdCascade();
}

void ScoringMech::moveCascadeTo(int position) {
  cascadeTarget = std::clamp(position, 0, static_cast<int>(kCascadeMaxPosition));
  cascadePositionMode = true;
}

void ScoringMech::toggleClaw() { clawPiston.toggle(); }

void ScoringMech::setClaw(bool open) { clawPiston.setValue(open); }

void ScoringMech::toggleRaise() { raisePiston.toggle(); }

void ScoringMech::setRaise(bool raised) { raisePiston.setValue(raised); }

void ScoringMech::cascadeTask() {
  while (true) {
    if (cascadePositionMode) {
      const double error = cascadeTarget - cascadePosition();
      const bool targetingBottom = cascadeTarget <= kCascadeBottomPosition;
      if ((targetingBottom && cascadeLeft.get_position() <= kCascadeBottomPosition) ||
          (!targetingBottom && std::fabs(error) <= kCascadeTolerance)) {
        holdCascade();
      } else if (error > 0) {
        cascadeDownRamp = 0;
        driveCascade(kCascadeUpVoltage);
      } else {
        cascadeDownRamp = std::min(cascadeDownRamp + kCascadeDownRampStep, kCascadeDownVoltage);
        driveCascade(-cascadeDownRamp);
      }
    }
    pros::delay(10);
  }
}

} // namespace barc
