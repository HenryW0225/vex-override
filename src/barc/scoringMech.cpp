#include "scoringMech.hpp"
#include "barc/log.hpp"
#include "pros/misc.hpp"
#include <algorithm>
#include <cmath>

using namespace std;
using namespace barc;

const int cascadeTop = 3300;
const int cascadeUpRpm = 525;
const int cascadeUpFinalRpm = 150;
const int cascadeUpTaperZone = 300;
const int cascadeUpStepRpm = 200;
const int cascadeTopReleaseZone = 100;
const int cascadeStallRpm = 50;
const int cascadeStallCycles = 10;

const int cascadeDownMax = 9500;
const int cascadeDownMin = 850;
const int cascadeDownTaperZone = 600;
const int cascadeDownStep = 600;
const int cascadeBottomLimit = 10;

const int cascadeBalanceZone = 400;
const int cascadeBalanceDeadband = 10;
const int cascadeBalanceGain = 12;
const int cascadeBalanceMax = 1500;

const int cascadeLogCycles = 5;

static int downLimitFor(double position) {
  if (position <= cascadeBottomLimit) {
    return 0;
  }
  if (position >= cascadeDownTaperZone) {
    return -cascadeDownMax;
  }
  return -int(cascadeDownMin + position / cascadeDownTaperZone * (cascadeDownMax - cascadeDownMin));
}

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

  logMessage(DEBUG,
             "CASCADE_CONFIG,port5_side=RIGHT,port6_side=LEFT,up_control=velocity,down_control=voltage,top_deg=%d,"
             "up_rpm=%d,up_final_rpm=%d,up_taper_deg=%d,up_step_rpm=%d,stall_rpm=%d,stall_cycles=%d,"
             "down_max_mV=%d,down_min_mV=%d,down_taper_deg=%d,down_step_mV=%d,bottom_stop_deg=%d,"
             "balance_zone_deg=%d,balance_deadband_deg=%d,balance_kp=%d,balance_max_mV=%d,"
             "telemetry_interval_ms=%d\n",
             cascadeTop, cascadeUpRpm, cascadeUpFinalRpm, cascadeUpTaperZone, cascadeUpStepRpm, cascadeStallRpm,
             cascadeStallCycles, cascadeDownMax, cascadeDownMin, cascadeDownTaperZone, cascadeDownStep,
             cascadeBottomLimit, cascadeBalanceZone, cascadeBalanceDeadband, cascadeBalanceGain, cascadeBalanceMax, cascadeLogCycles * 10);

  logMessage(DEBUG, "CASCADE_HEADER,time_ms,mode,target_rpm,target_mV,right_cmd_mV,left_cmd_mV,right_pos_deg,"
                    "left_pos_deg,average_pos_deg,spool_offset_deg,correction_mV,right_rpm,left_rpm,right_current_mA,"
                    "left_current_mA,right_voltage_mV,left_voltage_mV,right_power_W,left_power_W,right_torque_Nm,"
                    "left_torque_Nm,right_eff_pct,left_eff_pct,right_temp_C,left_temp_C,battery_mV\n");
}

void ScoringMech::moveIntake(int voltage) { intake.move(voltage); }

void ScoringMech::toggleClaw() { clawPiston.toggle(); }

void ScoringMech::toggleRaise() { raisePiston.toggle(); }

void ScoringMech::moveCascadeUp() {
  const double position = (cascadeLeft.get_position() + cascadeRight.get_position()) / 2;

  int limit = cascadeUpRpm;
  if (position > cascadeTop - cascadeUpTaperZone) {
    const double x = clamp((cascadeTop - position) / cascadeUpTaperZone, 0.0, 1.0);
    limit = cascadeUpFinalRpm + int(x * x * (3.0 - 2.0 * x) * (cascadeUpRpm - cascadeUpFinalRpm));
  }

  static int stallCycles = 0;
  const bool slow =
      fabs((cascadeLeft.get_actual_velocity() + cascadeRight.get_actual_velocity()) / 2) < cascadeStallRpm;
  stallCycles = (position > cascadeTop - cascadeUpTaperZone && slow) ? stallCycles + 1 : 0;

  static bool atTop = false;
  if (position >= cascadeTop || stallCycles >= cascadeStallCycles) {
    atTop = true;
  } else if (position < cascadeTop - cascadeTopReleaseZone) {
    atTop = false;
    stallCycles = 0;
  }

  targetCascadeVoltage = 0;
  targetCascadeVelocity = min(targetCascadeVelocity + cascadeUpStepRpm, atTop ? 0 : max(limit, 0));
}

void ScoringMech::moveCascadeDown() {
  const double position = max(cascadeLeft.get_position(), cascadeRight.get_position());

  targetCascadeVelocity = 0;
  targetCascadeVoltage = max(targetCascadeVoltage - cascadeDownStep, downLimitFor(position));
}

void ScoringMech::stopCascade() {
  targetCascadeVelocity *= 0.8;
  targetCascadeVoltage *= 0.8;
}

void ScoringMech::moveCascade() {
  const double leftPosition = cascadeLeft.get_position();
  const double rightPosition = cascadeRight.get_position();
  const double error = rightPosition - leftPosition;
  const double average = (leftPosition + rightPosition) / 2;

  const bool descending = targetCascadeVoltage < 0;
  const bool ascending = targetCascadeVelocity > 0;

  int correction = 0;
  if (descending && average < cascadeBalanceZone) {
    if (error > cascadeBalanceDeadband) {
      correction = min(int((error - cascadeBalanceDeadband) * cascadeBalanceGain), cascadeBalanceMax);
    } else if (error < -cascadeBalanceDeadband) {
      correction = max(int((error + cascadeBalanceDeadband) * cascadeBalanceGain), -cascadeBalanceMax);
    }
  }

  int left = 0;
  int right = 0;
  if (descending) {
    left = max(clamp(targetCascadeVoltage + correction, targetCascadeVoltage, 0), downLimitFor(leftPosition));
    right = max(clamp(targetCascadeVoltage - correction, targetCascadeVoltage, 0), downLimitFor(rightPosition));
  }

  static int logCounter = 0;
  if (++logCounter >= cascadeLogCycles) {
    logCounter = 0;
    const char *mode = ascending ? "UP" : descending ? "DOWN" : average <= cascadeBalanceZone ? "BOTTOM_BRAKE" : "HOLD";
    logMessage(DEBUG,
               "CASCADE_DATA,%u,%s,%d,%d,%d,%d,%.1f,%.1f,%.1f,%.1f,%d,%.1f,%.1f,%d,%d,%d,%d,%.2f,%.2f,%.2f,%.2f,"
               "%.0f,%.0f,%.1f,%.1f,%d\n",
               pros::millis(), mode, targetCascadeVelocity, targetCascadeVoltage, right, left, rightPosition,
               leftPosition, average, error, correction, cascadeRight.get_actual_velocity(),
               cascadeLeft.get_actual_velocity(), cascadeRight.get_current_draw(), cascadeLeft.get_current_draw(),
               cascadeRight.get_voltage(), cascadeLeft.get_voltage(), cascadeRight.get_power(), cascadeLeft.get_power(),
               cascadeRight.get_torque(), cascadeLeft.get_torque(), cascadeRight.get_efficiency(),
               cascadeLeft.get_efficiency(), cascadeRight.get_temperature(), cascadeLeft.get_temperature(),
               pros::battery::get_voltage());
  }

  static bool holding = false;
  const bool shouldHold = !ascending && !descending;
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

  if (ascending) {
    cascadeLeft.move_velocity(targetCascadeVelocity);
    cascadeRight.move_velocity(targetCascadeVelocity);
    return;
  }

  if (left == 0) {
    cascadeLeft.brake();
  } else {
    cascadeLeft.move_voltage(left);
  }
  if (right == 0) {
    cascadeRight.brake();
  } else {
    cascadeRight.move_voltage(right);
  }
}
