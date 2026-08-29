#include "scoringMech.hpp"
#include "algorithm"
#include "barc/log.hpp"

using namespace std;

using namespace barc;

ScoringMech::ScoringMech(pros::Motor cascadeLeft, pros::Motor cascadeRight, pros::Motor intakeMotor,
                         barc::Piston clawPiston, barc::Piston raisePiston)
    : cascadeLeft(cascadeLeft), cascadeRight(cascadeRight), intake(intakeMotor), clawPiston(clawPiston),
      raisePiston(raisePiston) {}

void ScoringMech::initialize() {
  cascadeLeft.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  cascadeRight.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  intake.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);

  cascadeLeft.tare_position();
  cascadeRight.tare_position();

  logMessage(DEBUG, "[cascade] initialize\n");
}
void ScoringMech::moveIntake(int voltage) { intake.move(voltage); }

void ScoringMech::moveCascadeUp() {
  int leftVoltage = cascadeLeft.get_voltage();
  int rightVoltage = cascadeRight.get_voltage();

  if (cascadeLeft.get_position() < 360 && cascadeRight.get_position() < 360) {
    targetCascadeVoltage = int(float(min(cascadeLeft.get_position(), cascadeRight.get_position()) / 360) * 12000);
    return;
  } else if (cascadeLeft.get_position() > 3000 && cascadeRight.get_position() > 3000) {
    targetCascadeVoltage =
        int(float(3360 - max(cascadeLeft.get_position(), cascadeRight.get_position()) / 360) * 12000);
    return;
  }

  targetCascadeVoltage = min(leftVoltage, rightVoltage) + 1000;

  logMessage(DEBUG, "[cascade] up %d\n", targetCascadeVoltage);
}

void ScoringMech::moveCascadeDown() {
  int leftVoltage = cascadeLeft.get_voltage();
  int rightVoltage = cascadeRight.get_voltage();

  if (cascadeLeft.get_position() < 360 && cascadeRight.get_position() < 360) {
    targetCascadeVoltage = -int(float(min(cascadeLeft.get_position(), cascadeRight.get_position()) / 360) * 12000);
    return;
  } else if (cascadeLeft.get_position() > 3000 && cascadeRight.get_position() > 3000) {
    targetCascadeVoltage =
        -int(float(3360 - max(cascadeLeft.get_position(), cascadeRight.get_position()) / 360) * 12000);
    return;
  }

  targetCascadeVoltage = max(leftVoltage, rightVoltage) - 1000;

  logMessage(DEBUG, "[cascade] down %d\n", targetCascadeVoltage);
}

void ScoringMech::stopCascade() {
  targetCascadeVoltage *= 0.8;

  logMessage(DEBUG, "[cascade] stop %d\n", targetCascadeVoltage);
}

void ScoringMech::moveCascade() {
  int offset;
  if (cascadeLeft.get_position() > cascadeRight.get_position()) {
    offset = cascadeLeft.get_position() - cascadeRight.get_position();
  } else if (cascadeRight.get_position() > cascadeLeft.get_position()) {
    offset = cascadeRight.get_position() - cascadeLeft.get_position();
  } else {
    offset = 0;
  }

  if (offset < 100) {
    offset = 0;
  }

  logMessage(DEBUG, "[cascade] L %.0f R %.0f offset %d target %d\n", cascadeLeft.get_position(),
             cascadeRight.get_position(), offset, targetCascadeVoltage);

  cascadeLeft.move_voltage(targetCascadeVoltage + offset);
  cascadeRight.move_voltage(targetCascadeVoltage - offset);
}