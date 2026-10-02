#include "barc/scoringMech.hpp"

#include <algorithm>

namespace {
constexpr double kCascadeMaxPosition = 4000;
constexpr int kCascadeUpVoltage = 12000;
constexpr int kCascadeDownVoltage = 9000;
constexpr int kCascadeDownRampStep = 300;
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
  if (cascadePosition() >= kCascadeMaxPosition) {
    holdCascade();
    return;
  }
  cascadeDownRamp = 0;
  driveCascade(kCascadeUpVoltage);
}

void ScoringMech::moveCascadeDown() {
  if (cascadePosition() <= 0) {
    holdCascade();
    return;
  }
  cascadeDownRamp = std::min(cascadeDownRamp + kCascadeDownRampStep, kCascadeDownVoltage);
  driveCascade(-cascadeDownRamp);
}

void ScoringMech::cascadeRest() { holdCascade(); }

} // namespace barc
