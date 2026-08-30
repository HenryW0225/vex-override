#include "scoringMech.hpp"
#include "algorithm"
#include "barc/log.hpp"

using namespace std;

using namespace barc;

const int cascadeTop = 3250;
const int cascadeUpTaperZone = 100;
const int cascadeDownTaperZone = 400;
const int cascadeBottomLimit = 2;
const int cascadeTopReleaseZone = 100;
const int cascadeUpMax = 12000;
const int cascadeUpMin = 8000;
const int cascadeDownMax = 10500;
const int cascadeDownMin = 850;
const int cascadeUpStep = 1000;
const int cascadeDownStep = 350;
const int cascadeOffsetDeadband = 100;
const int cascadeOffsetGain = 4;
const int cascadeBalanceZone = 400;
const int cascadeBalanceDeadband = 10;
const int cascadeBalanceGain = 12;
const int cascadeOffsetMax = 1500;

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

  logMessage(DEBUG, "[cascade] ms,Lpos,Rpos,error,correction,target,Lrpm,Rrpm,LmA,RmA,LmV,RmV,LW,RW,LNm,RNm,Leff,Reff,"
                    "LtempC,RtempC\n");

  logMessage(DEBUG, "[cascade] initialize\n");
}
void ScoringMech::moveIntake(int voltage) { intake.move(voltage); }

void ScoringMech::moveCascadeUp() {
  const double position = max(cascadeLeft.get_position(), cascadeRight.get_position());

  int limit = cascadeUpMax;
  if (position > cascadeTop - cascadeUpTaperZone) {
    limit = cascadeUpMin + int((cascadeTop - position) / cascadeUpTaperZone * (cascadeUpMax - cascadeUpMin));
  }
  static bool atTop = false;
  if (position >= cascadeTop) {
    atTop = true;
  } else if (position < cascadeTop - cascadeTopReleaseZone) {
    atTop = false;
  }
  if (atTop) {
    limit = 0;
  }
  limit = max(limit, 0);

  targetCascadeVoltage = min(targetCascadeVoltage + cascadeUpStep, limit);
}

void ScoringMech::moveCascadeDown() {
  const double position = min(cascadeLeft.get_position(), cascadeRight.get_position());

  int limit = -cascadeDownMax;
  if (position < cascadeDownTaperZone) {
    limit = -int(cascadeDownMin + position / cascadeDownTaperZone * (cascadeDownMax - cascadeDownMin));
  }
  if (position <= cascadeBottomLimit) {
    limit = 0;
  }

  targetCascadeVoltage = max(targetCascadeVoltage - cascadeDownStep, limit);
}

void ScoringMech::stopCascade() {
  targetCascadeVoltage *= 0.8;
}

void ScoringMech::moveCascade() {
  const double leftPosition = cascadeLeft.get_position();
  const double rightPosition = cascadeRight.get_position();
  const double error = rightPosition - leftPosition;

  const bool balancing = (leftPosition + rightPosition) / 2 < cascadeBalanceZone;
  const int deadband = balancing ? cascadeBalanceDeadband : cascadeOffsetDeadband;
  const int gain = balancing ? cascadeBalanceGain : cascadeOffsetGain;

  int correction = 0;
  if (error > deadband) {
    correction = min(int((error - deadband) * gain), cascadeOffsetMax);
  } else if (error < -deadband) {
    correction = max(int((error + deadband) * gain), -cascadeOffsetMax);
  }

  static int logCounter = 0;
  if (++logCounter >= 25) {
    logCounter = 0;
    logMessage(DEBUG, "[cascade] %u,%.0f,%.0f,%.0f,%d,%d,%.0f,%.0f,%d,%d,%d,%d,%.2f,%.2f,%.2f,%.2f,%.0f,%.0f,%.0f,%.0f\n",
               pros::millis(), leftPosition, rightPosition, error, correction, targetCascadeVoltage,
               cascadeLeft.get_actual_velocity(), cascadeRight.get_actual_velocity(), cascadeLeft.get_current_draw(),
               cascadeRight.get_current_draw(), cascadeLeft.get_voltage(), cascadeRight.get_voltage(),
               cascadeLeft.get_power(), cascadeRight.get_power(), cascadeLeft.get_torque(), cascadeRight.get_torque(),
               cascadeLeft.get_efficiency(), cascadeRight.get_efficiency(), cascadeLeft.get_temperature(),
               cascadeRight.get_temperature());
  }

  static bool holding = false;
  const bool shouldHold = targetCascadeVoltage == 0;
  if (shouldHold != holding) {
    holding = shouldHold;
    const pros::motor_brake_mode_e_t mode = shouldHold ? pros::E_MOTOR_BRAKE_HOLD : pros::E_MOTOR_BRAKE_BRAKE;
    cascadeLeft.set_brake_mode(mode);
    cascadeRight.set_brake_mode(mode);
  }

  if (shouldHold) {
    cascadeLeft.brake();
    cascadeRight.brake();
    return;
  }

  const int low = min(targetCascadeVoltage, 0);
  const int high = max(targetCascadeVoltage, 0);
  cascadeLeft.move_voltage(clamp(targetCascadeVoltage + correction, low, high));
  cascadeRight.move_voltage(clamp(targetCascadeVoltage - correction, low, high));
}
