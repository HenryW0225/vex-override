#include "scoringMech.hpp"
#include "barc/log.hpp"
#include "pros/misc.hpp"
#include <algorithm>
#include <cmath>

using namespace std;
using namespace barc;

const int cascadeTop = 3400;
const int cascadeHardTop = 3500;
const int cascadeUpRpm = 525;
const int cascadeUpFinalRpm = 150;
const int cascadeUpTaperZone = 300;
const int cascadeUpStepRpm = 200;
const int cascadeTopReleaseZone = 100;
const int cascadeStallRpm = 50;
const int cascadeStallCycles = 6;

const int cascadeDownMax = 9500;
const int cascadeDownMin = 850;
const int cascadeDownTaperZone = 600;
const int cascadeDownStep = 600;
const int cascadeBottomCoastZone = 150;
const int cascadeBottomLimit = 10;
const int cascadeBottomFinishZone = 50;
const int cascadeBottomTensionVoltage = 600;
const int cascadeBottomBrakeCycles = 3;
const int cascadeBottomBalanceCycles = 50;
const int cascadeBottomTensionCycles = 9;

const int cascadeBalanceZone = 400;
const int cascadeBalanceDeadband = 10;
const int cascadeBalanceGain = 12;
const int cascadeBalanceMax = 1500;

const int cascadeLoadLeadTarget = 710;
const int cascadeLoadLeadRpm = 400;
const int cascadeLoadBalanceRpm = 600;
const int cascadeLoadTolerance = 15;
const int cascadeLoadTimeoutMs = 1500;
const int cascadeLoadSettleMs = 100;
const int cascadeMoveTolerance = 15;
const double cascadeMoveGain = 1.44;
const int cascadeMoveMaxRpm = 380;
const int cascadeMoveMinRpm = 40;
const int cascadeMoveTimeout = 300;

const int cascadeLogCycles = 5;
const int cascadeIdleLogCycles = 25;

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
             "hard_top_deg=%d,"
             "up_rpm=%d,up_final_rpm=%d,up_taper_deg=%d,up_step_rpm=%d,stall_rpm=%d,stall_cycles=%d,"
             "down_max_mV=%d,down_min_mV=%d,down_taper_deg=%d,down_step_mV=%d,bottom_coast_deg=%d,bottom_stop_deg=%d,"
             "bottom_finish_zone_deg=%d,bottom_tension_mV=%d,bottom_brake_ms=%d,bottom_balance_max_ms=%d,"
             "bottom_tension_ms=%d,"
             "balance_zone_deg=%d,balance_deadband_deg=%d,balance_kp=%d,balance_max_mV=%d,"
             "moving_telemetry_interval_ms=%d,idle_telemetry_interval_ms=%d\n",
             cascadeTop, cascadeHardTop, cascadeUpRpm, cascadeUpFinalRpm, cascadeUpTaperZone, cascadeUpStepRpm,
             cascadeStallRpm, cascadeStallCycles, cascadeDownMax, cascadeDownMin, cascadeDownTaperZone, cascadeDownStep,
             cascadeBottomCoastZone, cascadeBottomLimit, cascadeBottomFinishZone, cascadeBottomTensionVoltage,
             cascadeBottomBrakeCycles * 10, cascadeBottomBalanceCycles * 10, cascadeBottomTensionCycles * 10,
             cascadeBalanceZone,
             cascadeBalanceDeadband, cascadeBalanceGain, cascadeBalanceMax, cascadeLogCycles * 10,
             cascadeIdleLogCycles * 10);

  logMessage(DEBUG, "CASCADE_HEADER,time_ms,mode,target_rpm,target_mV,right_cmd_mV,left_cmd_mV,right_pos_deg,"
                    "left_pos_deg,average_pos_deg,spool_offset_deg,correction_mV,right_rpm,left_rpm,right_current_mA,"
                    "left_current_mA,right_voltage_mV,left_voltage_mV,right_power_W,left_power_W,right_torque_Nm,"
                    "left_torque_Nm,right_eff_pct,left_eff_pct,right_temp_C,left_temp_C,battery_mV,right_brake_mode,"
                    "left_brake_mode\n");
}

void ScoringMech::moveIntake(int voltage) { intake.move(voltage); }

void ScoringMech::moveCascadeTo(int position) {
  moveCascadeTo(position, cascadeMoveMaxRpm, cascadeMoveMinRpm, cascadeMoveGain);
}

void ScoringMech::moveCascadeTo(int position, int maxRpm, int minRpm, double gain) {
  cascadeBottomStage = CascadeBottomStage::NORMAL;
  cascadeDownPressed = false;
  cascadeTargetPosition = clamp(position, cascadeBottomLimit, cascadeTop);
  logMessage(DEBUG,
             "CASCADE_EVENT,%u,event=MOVE_TO,target=%d,max_rpm=%d,min_rpm=%d,gain=%.2f,right_pos=%.1f,left_pos=%.1f\n",
             pros::millis(), cascadeTargetPosition, maxRpm, minRpm, gain, cascadeRight.get_position(),
             cascadeLeft.get_position());
  cascadeMoveMax = maxRpm;
  cascadeMoveMin = minRpm;
  cascadeMoveK = gain;
  cascadeAutoCycles = 0;
  cascadeAuto = true;
}

void ScoringMech::moveToLoad() {
  logMessage(DEBUG,
             "CASCADE_EVENT,%u,event=LOAD_START,left_target=%d,lead_rpm=%d,balance_rpm=%d,right_pos=%.1f,"
             "left_pos=%.1f\n",
             pros::millis(), cascadeLoadLeadTarget, cascadeLoadLeadRpm, cascadeLoadBalanceRpm,
             cascadeRight.get_position(), cascadeLeft.get_position());

  cascadeAuto = false;
  targetCascadeVelocity = 0;
  targetCascadeVoltage = 0;
  cascadeBottomStage = CascadeBottomStage::NORMAL;
  cascadeDownPressed = false;

  cascadeLeft.set_brake_mode(pros::MotorBrake::hold);
  cascadeRight.set_brake_mode(pros::MotorBrake::hold);
  cascadeRight.brake();

  const uint32_t leadStart = pros::millis();
  cascadeLeft.move_absolute(cascadeLoadLeadTarget, cascadeLoadLeadRpm);
  while (cascadeLeft.get_position() < cascadeLoadLeadTarget - cascadeLoadTolerance &&
         pros::millis() - leadStart < cascadeLoadTimeoutMs) {
    pros::delay(10);
  }
  const uint32_t leadTime = pros::millis() - leadStart;
  cascadeLeft.brake();

  if (cascadeLeft.get_position() < cascadeLoadLeadTarget - cascadeLoadTolerance) {
    logMessage(DEBUG, "CASCADE_EVENT,%u,event=LOAD_TIMEOUT,stage=LEFT_LEAD,right_pos=%.1f,left_pos=%.1f\n",
               pros::millis(), cascadeRight.get_position(), cascadeLeft.get_position());
    return;
  }

  raisePiston.setValue(Piston::CLOSED);
  clawPiston.setValue(Piston::OPEN);
  logMessage(DEBUG, "CASCADE_EVENT,%u,event=LOAD_CLAW_READY,right_pos=%.1f,left_pos=%.1f\n", pros::millis(),
             cascadeRight.get_position(), cascadeLeft.get_position());

  pros::delay(cascadeLoadSettleMs);

  const bool balanced = rebalanceCascade();
  logMessage(DEBUG, "CASCADE_EVENT,%u,event=%s,lead_ms=%u,settle_ms=%d\n", pros::millis(),
             balanced ? "LOAD_DONE" : "LOAD_BALANCE_TIMEOUT", leadTime, cascadeLoadSettleMs);
}

bool ScoringMech::rebalanceCascade() {
  cascadeAuto = false;
  targetCascadeVelocity = 0;
  targetCascadeVoltage = 0;
  cascadeBottomStage = CascadeBottomStage::NORMAL;
  cascadeDownPressed = false;

  const double balanceTarget = (cascadeRight.get_position() + cascadeLeft.get_position()) / 2;
  const uint32_t balanceStart = pros::millis();
  cascadeRight.move_absolute(balanceTarget, cascadeLoadBalanceRpm);
  cascadeLeft.move_absolute(balanceTarget, cascadeLoadBalanceRpm);
  while ((fabs(cascadeRight.get_position() - balanceTarget) > cascadeLoadTolerance ||
          fabs(cascadeLeft.get_position() - balanceTarget) > cascadeLoadTolerance) &&
         pros::millis() - balanceStart < cascadeLoadTimeoutMs) {
    pros::delay(10);
  }

  const uint32_t balanceTime = pros::millis() - balanceStart;
  cascadeRight.brake();
  cascadeLeft.brake();
  const bool balanced = fabs(cascadeRight.get_position() - balanceTarget) <= cascadeLoadTolerance &&
                        fabs(cascadeLeft.get_position() - balanceTarget) <= cascadeLoadTolerance;
  logMessage(DEBUG,
             "CASCADE_EVENT,%u,event=%s,target=%.1f,right_pos=%.1f,left_pos=%.1f,offset=%.1f,elapsed_ms=%u\n",
             pros::millis(), balanced ? "REBALANCE_DONE" : "REBALANCE_TIMEOUT", balanceTarget,
             cascadeRight.get_position(), cascadeLeft.get_position(),
             cascadeRight.get_position() - cascadeLeft.get_position(), balanceTime);
  return balanced;
}

void ScoringMech::toggleClaw() {
  clawPiston.toggle();
  logMessage(DEBUG, "CASCADE_EVENT,%u,event=CLAW,open=%d\n", pros::millis(), clawPiston.getValue() ? 1 : 0);
}

void ScoringMech::toggleRaise() {
  raisePiston.toggle();
  logMessage(DEBUG, "CASCADE_EVENT,%u,event=RAISE,open=%d\n", pros::millis(), raisePiston.getValue() ? 1 : 0);
}

void ScoringMech::moveCascadeUp() {
  if (cascadeAuto || cascadeBottomStage != CascadeBottomStage::NORMAL) {
    return;
  }

  cascadeDownPressed = false;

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
  const bool hardTop = max(cascadeLeft.get_position(), cascadeRight.get_position()) >= cascadeHardTop;
  const char *stopReason = hardTop                              ? "HARD_LIMIT"
                           : position >= cascadeTop             ? "TARGET"
                           : stallCycles >= cascadeStallCycles ? "STALL"
                                                               : nullptr;
  if (!atTop && stopReason) {
    atTop = true;
    logMessage(DEBUG,
               "CASCADE_EVENT,%u,event=TOP_STOP,reason=%s,right_pos=%.1f,left_pos=%.1f,right_rpm=%.1f,left_rpm=%.1f,"
               "right_current_mA=%d,left_current_mA=%d\n",
               pros::millis(), stopReason, cascadeRight.get_position(), cascadeLeft.get_position(),
               cascadeRight.get_actual_velocity(), cascadeLeft.get_actual_velocity(), cascadeRight.get_current_draw(),
               cascadeLeft.get_current_draw());
  } else if (position < cascadeTop - cascadeTopReleaseZone) {
    atTop = false;
    stallCycles = 0;
  }

  targetCascadeVoltage = 0;
  targetCascadeVelocity = min(targetCascadeVelocity + cascadeUpStepRpm, atTop ? 0 : max(limit, 0));
}

void ScoringMech::moveCascadeDown() {
  if (cascadeAuto) {
    return;
  }

  cascadeDownPressed = true;
  if (cascadeBottomStage != CascadeBottomStage::NORMAL) {
    return;
  }

  const double position = max(cascadeLeft.get_position(), cascadeRight.get_position());

  targetCascadeVelocity = 0;
  targetCascadeVoltage = position <= cascadeBottomCoastZone
                             ? 0
                             : max(targetCascadeVoltage - cascadeDownStep, downLimitFor(position));
}

void ScoringMech::stopCascade() {
  if (cascadeAuto) {
    return;
  }

  targetCascadeVelocity *= 0.8;
  targetCascadeVoltage = 0;

  const double leftPosition = cascadeLeft.get_position();
  const double rightPosition = cascadeRight.get_position();
  const bool reachedBottom = max(leftPosition, rightPosition) <= cascadeBottomFinishZone;
  if (cascadeDownPressed && cascadeBottomStage == CascadeBottomStage::NORMAL && reachedBottom) {
    cascadeBottomStage = CascadeBottomStage::BRAKING;
    cascadeBottomCycles = 0;
    logMessage(DEBUG, "CASCADE_EVENT,%u,event=BOTTOM_FINISH_START,right_pos=%.1f,left_pos=%.1f,offset=%.1f\n",
               pros::millis(), rightPosition, leftPosition, rightPosition - leftPosition);
  }
  cascadeDownPressed = false;
}

void ScoringMech::moveCascade() {
  const double leftPosition = cascadeLeft.get_position();
  const double rightPosition = cascadeRight.get_position();
  const double error = rightPosition - leftPosition;
  const double average = (leftPosition + rightPosition) / 2;
  const bool bottomCoasting = cascadeDownPressed && cascadeBottomStage == CascadeBottomStage::NORMAL &&
                              max(leftPosition, rightPosition) <= cascadeBottomCoastZone;

  if (cascadeAuto) {
    if (++cascadeAutoCycles >= cascadeMoveTimeout) {
      targetCascadeVelocity = 0;
      targetCascadeVoltage = 0;
      cascadeAuto = false;
      logMessage(DEBUG, "CASCADE_EVENT,%u,event=MOVE_TIMEOUT,target=%d,right_pos=%.1f,left_pos=%.1f\n", pros::millis(),
                 cascadeTargetPosition, rightPosition, leftPosition);
    } else {
      const double remaining = cascadeTargetPosition - average;
      targetCascadeVoltage = 0;
      if (fabs(remaining) <= cascadeMoveTolerance) {
        targetCascadeVelocity = 0;
        logMessage(
            DEBUG,
            "CASCADE_EVENT,%u,event=MOVE_DONE,target=%d,right_pos=%.1f,left_pos=%.1f,offset=%.1f,elapsed_ms=%d\n",
            pros::millis(), cascadeTargetPosition, rightPosition, leftPosition, error, cascadeAutoCycles * 10);
        cascadeAuto = false;
      } else {
        const int speed = clamp(int(fabs(remaining) * cascadeMoveK), cascadeMoveMin, cascadeMoveMax);
        targetCascadeVelocity = remaining > 0 ? speed : -speed;
      }
    }
  }

  const bool descending = targetCascadeVoltage < 0;
  const bool ascending = targetCascadeVelocity != 0;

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

  if (cascadeBottomStage == CascadeBottomStage::BALANCING) {
    left = error > cascadeBalanceDeadband ? cascadeBottomTensionVoltage : 0;
    right = error < -cascadeBalanceDeadband ? cascadeBottomTensionVoltage : 0;
  } else if (cascadeBottomStage == CascadeBottomStage::TENSIONING) {
    left = cascadeBottomTensionVoltage;
    right = cascadeBottomTensionVoltage;
  }

  const bool shouldHold = !ascending && !descending;
  const bool atBottom = max(leftPosition, rightPosition) <= cascadeBottomFinishZone;
  const pros::MotorBrake brakeMode =
      bottomCoasting                                      ? pros::MotorBrake::coast
      : cascadeBottomStage != CascadeBottomStage::NORMAL ? pros::MotorBrake::brake
      : shouldHold && !atBottom                           ? pros::MotorBrake::hold
                                                          : pros::MotorBrake::brake;
  const bool brakeModeChanged =
      cascadeLeft.get_brake_mode() != brakeMode || cascadeRight.get_brake_mode() != brakeMode;
  if (brakeModeChanged) {
    cascadeLeft.set_brake_mode(brakeMode);
    cascadeRight.set_brake_mode(brakeMode);
  }

  static int logCounter = 0;
  const bool moving =
      cascadeAuto || ascending || descending || bottomCoasting || cascadeBottomStage != CascadeBottomStage::NORMAL;
  const int logInterval = moving ? cascadeLogCycles : cascadeIdleLogCycles;
  if (++logCounter >= logInterval || brakeModeChanged) {
    logCounter = 0;
    const char *mode = cascadeBottomStage == CascadeBottomStage::BRAKING      ? "BOTTOM_BRAKE"
                       : cascadeBottomStage == CascadeBottomStage::BALANCING   ? "BOTTOM_BALANCE"
                       : cascadeBottomStage == CascadeBottomStage::TENSIONING ? "BOTTOM_TENSION"
                       : bottomCoasting                                       ? "BOTTOM_COAST"
                       : cascadeAuto                                          ? "AUTO"
                       : ascending                                            ? "UP"
                       : descending                                           ? "DOWN"
                       : max(leftPosition, rightPosition) <= cascadeBottomFinishZone ? "BOTTOM_IDLE"
                                                                                      : "HOLD";
    logMessage(DEBUG,
               "CASCADE_DATA,%u,%s,%d,%d,%d,%d,%.1f,%.1f,%.1f,%.1f,%d,%.1f,%.1f,%d,%d,%d,%d,%.2f,%.2f,%.2f,%.2f,"
               "%.0f,%.0f,%.1f,%.1f,%d,%d,%d\n",
               pros::millis(), mode, targetCascadeVelocity, targetCascadeVoltage, right, left, rightPosition,
               leftPosition, average, error, correction, cascadeRight.get_actual_velocity(),
               cascadeLeft.get_actual_velocity(), cascadeRight.get_current_draw(), cascadeLeft.get_current_draw(),
               cascadeRight.get_voltage(), cascadeLeft.get_voltage(), cascadeRight.get_power(), cascadeLeft.get_power(),
               cascadeRight.get_torque(), cascadeLeft.get_torque(), cascadeRight.get_efficiency(),
               cascadeLeft.get_efficiency(), cascadeRight.get_temperature(), cascadeLeft.get_temperature(),
               pros::battery::get_voltage(), static_cast<int>(cascadeRight.get_brake_mode()),
               static_cast<int>(cascadeLeft.get_brake_mode()));
  }

  if (cascadeBottomStage != CascadeBottomStage::NORMAL) {
    if (cascadeBottomStage == CascadeBottomStage::BALANCING) {
      // Wind only the lower spool until both strings have matching tension.
      const bool balanced = fabs(error) <= cascadeBalanceDeadband;
      const bool timedOut = ++cascadeBottomCycles >= cascadeBottomBalanceCycles;
      if (balanced || timedOut) {
        logMessage(DEBUG,
                   "CASCADE_EVENT,%u,event=BOTTOM_BALANCE_DONE,reason=%s,right_pos=%.1f,left_pos=%.1f,offset=%.1f\n",
                   pros::millis(), balanced ? "ALIGNED" : "TIMEOUT", rightPosition, leftPosition, error);
        cascadeBottomStage = CascadeBottomStage::TENSIONING;
        cascadeBottomCycles = 0;
        cascadeLeft.brake();
        cascadeRight.brake();
      } else {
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
    } else if (cascadeBottomStage == CascadeBottomStage::TENSIONING) {
      cascadeLeft.move_voltage(left);
      cascadeRight.move_voltage(right);
      if (++cascadeBottomCycles >= cascadeBottomTensionCycles) {
        cascadeBottomStage = CascadeBottomStage::NORMAL;
        logMessage(DEBUG, "CASCADE_EVENT,%u,event=BOTTOM_FINISH_DONE,right_pos=%.1f,left_pos=%.1f,offset=%.1f\n",
                   pros::millis(), rightPosition, leftPosition, error);
      }
    } else {
      cascadeLeft.brake();
      cascadeRight.brake();
      if (cascadeBottomStage == CascadeBottomStage::BRAKING &&
          ++cascadeBottomCycles >= cascadeBottomBrakeCycles) {
        cascadeBottomStage = CascadeBottomStage::BALANCING;
        cascadeBottomCycles = 0;
      }
    }
    return;
  }

  if (bottomCoasting) {
    cascadeLeft.brake();
    cascadeRight.brake();
    return;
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
