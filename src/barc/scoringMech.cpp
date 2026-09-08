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
const int cascadeBottomTensionCycles = 25;

const int cascadeBalanceZone = 400;
const int cascadeBalanceDeadband = 10;
const int cascadeBalanceGain = 12;
const int cascadeBalanceMax = 1500;

const int cascadeLoadLeadTarget = 710;
const int cascadeLoadLeadRpm = 400;
const int cascadeLoadBalanceRpm = 600;
const int cascadeLoadTolerance = 15;
const int cascadeLoadDescendCycles = 300;
const int cascadeLoadJamCycles = 20;
const int cascadeLoadStageCycles = 150;
const int cascadeLoadSettleCycles = 10;

const int cascadeCalibrateRpm = 30;
const int cascadeCalibrateRange = 720;
const int cascadeCalibrateTensionCycles = 100;
const int cascadeCalibrateTensionVoltage = -600;
const int cascadeCalibrateTensionHold = 25;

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
             "hard_top_deg=%d,up_rpm=%d,up_final_rpm=%d,up_taper_deg=%d,up_step_rpm=%d,top_release_deg=%d,"
             "stall_rpm=%d,stall_cycles=%d,"
             "down_max_mV=%d,down_min_mV=%d,down_taper_deg=%d,down_step_mV=%d,bottom_coast_deg=%d,bottom_stop_deg=%d,"
             "bottom_finish_zone_deg=%d,bottom_tension_mV=%d,bottom_brake_ms=%d,bottom_balance_max_ms=%d,"
             "bottom_tension_ms=%d,"
             "balance_zone_deg=%d,balance_deadband_deg=%d,balance_kp=%d,balance_max_mV=%d,"
             "load_lead_deg=%d,load_lead_rpm=%d,load_balance_rpm=%d,load_tolerance_deg=%d,load_descend_max_ms=%d,"
             "load_stage_max_ms=%d,load_settle_ms=%d,load_jam_ms=%d,"
             "calibrate_rpm=%d,calibrate_range_deg=%d,calibrate_tension_delay_ms=%d,"
             "calibrate_tension_mV=%d,calibrate_tension_ms=%d,"
             "moving_telemetry_interval_ms=%d,idle_telemetry_interval_ms=%d\n",
             cascadeTop, cascadeHardTop, cascadeUpRpm, cascadeUpFinalRpm, cascadeUpTaperZone, cascadeUpStepRpm,
             cascadeTopReleaseZone, cascadeStallRpm, cascadeStallCycles, cascadeDownMax, cascadeDownMin,
             cascadeDownTaperZone, cascadeDownStep, cascadeBottomCoastZone, cascadeBottomLimit,
             cascadeBottomFinishZone, cascadeBottomTensionVoltage, cascadeBottomBrakeCycles * 10,
             cascadeBottomBalanceCycles * 10, cascadeBottomTensionCycles * 10, cascadeBalanceZone,
             cascadeBalanceDeadband, cascadeBalanceGain, cascadeBalanceMax, cascadeLoadLeadTarget, cascadeLoadLeadRpm,
             cascadeLoadBalanceRpm, cascadeLoadTolerance, cascadeLoadDescendCycles * 10, cascadeLoadStageCycles * 10,
             cascadeLoadSettleCycles * 10, cascadeLoadJamCycles * 10, cascadeCalibrateRpm, cascadeCalibrateRange,
             cascadeCalibrateTensionCycles * 10, cascadeCalibrateTensionVoltage, cascadeCalibrateTensionHold * 10,
             cascadeLogCycles * 10, cascadeIdleLogCycles * 10);

  logMessage(DEBUG, "CASCADE_HEADER,time_ms,mode,target_rpm,target_mV,right_cmd_mV,left_cmd_mV,right_pos_deg,"
                    "left_pos_deg,average_pos_deg,spool_offset_deg,correction_mV,right_rpm,left_rpm,right_current_mA,"
                    "left_current_mA,right_voltage_mV,left_voltage_mV,right_power_W,left_power_W,right_torque_Nm,"
                    "left_torque_Nm,right_eff_pct,left_eff_pct,right_temp_C,left_temp_C,battery_mV,right_brake_mode,"
                    "left_brake_mode\n");
}

void ScoringMech::moveIntake(int voltage) { intake.move(voltage); }

bool ScoringMech::cascadeBusy() const { return cascadeAuto || cascadeLoadStage != CascadeLoadStage::NONE; }

void ScoringMech::moveCascadeTo(int position) {
  moveCascadeTo(position, cascadeMoveMaxRpm, cascadeMoveMinRpm, cascadeMoveGain);
}

void ScoringMech::moveCascadeTo(int position, int maxRpm, int minRpm, double gain) {
  cascadeBottomStage = CascadeBottomStage::NORMAL;
  cascadeLoadStage = CascadeLoadStage::NONE;
  cascadeCalibrate = 0;
  cascadeCalibratePending = false;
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
             "CASCADE_EVENT,%u,event=LOAD_START,lead_target=%d,lead_rpm=%d,balance_rpm=%d,right_pos=%.1f,"
             "left_pos=%.1f,offset=%.1f\n",
             pros::millis(), cascadeLoadLeadTarget, cascadeLoadLeadRpm, cascadeLoadBalanceRpm,
             cascadeRight.get_position(), cascadeLeft.get_position(),
             cascadeRight.get_position() - cascadeLeft.get_position());

  cascadeAuto = false;
  cascadeCalibrate = 0;
  cascadeCalibratePending = false;
  targetCascadeVelocity = 0;
  targetCascadeVoltage = 0;
  cascadeBottomStage = CascadeBottomStage::NORMAL;
  cascadeDownPressed = false;
  cascadeLoadCycles = 0;
  cascadeLoadStallCycles = 0;
  cascadeLoadBottomDone = false;
  cascadeLoadStage = CascadeLoadStage::DESCEND;
}

void ScoringMech::resetCascade() {
  cascadeAuto = false;
  cascadeLoadStage = CascadeLoadStage::NONE;
  cascadeBottomStage = CascadeBottomStage::NORMAL;
  cascadeCalibrate = 0;
  cascadeCalibratePending = false;
  cascadeDownPressed = false;
  targetCascadeVelocity = 0;
  targetCascadeVoltage = 0;
  cascadeLeft.brake();
  cascadeRight.brake();
}

// autonomous is single threaded and never reaches the opcontrol loop, so it has to tick moveCascade itself
void ScoringMech::waitForCascade(int timeoutMs) {
  const uint32_t start = pros::millis();
  do {
    moveCascade();
    pros::delay(10);
  } while (cascadeBusy() && pros::millis() - start < uint32_t(timeoutMs));
  moveCascade();
}

void ScoringMech::startRebalance(double rightPosition, double leftPosition) {
  cascadeLoadBalanceTarget = max((rightPosition + leftPosition) / 2, 0.0);
  cascadeLoadCycles = 0;
  cascadeLoadStage = CascadeLoadStage::REBALANCE;
  logMessage(DEBUG, "CASCADE_EVENT,%u,event=REBALANCE_START,target=%.1f,right_pos=%.1f,left_pos=%.1f,offset=%.1f\n",
             pros::millis(), cascadeLoadBalanceTarget, rightPosition, leftPosition, rightPosition - leftPosition);
}

void ScoringMech::endLoad(const char *reason, double rightPosition, double leftPosition) {
  cascadeLoadStage = CascadeLoadStage::NONE;
  cascadeLoadCycles = 0;
  targetCascadeVelocity = 0;
  targetCascadeVoltage = 0;
  cascadeLeft.brake();
  cascadeRight.brake();
  logMessage(DEBUG, "CASCADE_EVENT,%u,event=%s,right_pos=%.1f,left_pos=%.1f,offset=%.1f\n", pros::millis(), reason,
             rightPosition, leftPosition, rightPosition - leftPosition);
}

void ScoringMech::startBottomFinish(double rightPosition, double leftPosition) {
  cascadeBottomStage = CascadeBottomStage::BRAKING;
  cascadeBottomCycles = 0;
  logMessage(DEBUG, "CASCADE_EVENT,%u,event=BOTTOM_FINISH_START,right_pos=%.1f,left_pos=%.1f,offset=%.1f\n",
             pros::millis(), rightPosition, leftPosition, rightPosition - leftPosition);
}

void ScoringMech::stepDescent(double position) {
  targetCascadeVelocity = 0;
  targetCascadeVoltage = position <= cascadeBottomCoastZone
                             ? 0
                             : max(targetCascadeVoltage - cascadeDownStep, downLimitFor(position));
}

void ScoringMech::updateLoadStage(double leftPosition, double rightPosition, double error) {
  if (cascadeLoadStage == CascadeLoadStage::NONE) {
    return;
  }

  if (cascadeLoadStage == CascadeLoadStage::DESCEND) {
    // the bottom finish squares and tensions the spools before anything winds up
    if (cascadeBottomStage != CascadeBottomStage::NORMAL) {
      cascadeLoadBottomDone = true;
      return;
    }

    const double descentPosition = max(leftPosition, rightPosition);
    const bool stopped = fabs(cascadeLeft.get_actual_velocity()) < cascadeStallRpm &&
                         fabs(cascadeRight.get_actual_velocity()) < cascadeStallRpm;

    if (cascadeLoadBottomDone) {
      cascadeDownPressed = false;
      cascadeLoadCycles = 0;
      cascadeLoadStage = CascadeLoadStage::LEAD;
      return;
    }

    // below the coast zone there is no down authority left, so resting anywhere in it is the bottom
    if (stopped && descentPosition <= cascadeBottomCoastZone) {
      cascadeDownPressed = false;
      startBottomFinish(rightPosition, leftPosition);
      return;
    }

    // stopped higher up under real down voltage means something is jammed: stop pulling string off the spools
    cascadeLoadStallCycles =
        (stopped && targetCascadeVoltage <= -cascadeDownMin) ? cascadeLoadStallCycles + 1 : 0;
    if (cascadeLoadStallCycles >= cascadeLoadJamCycles || ++cascadeLoadCycles >= cascadeLoadDescendCycles) {
      cascadeDownPressed = false;
      endLoad("LOAD_TIMEOUT_DESCEND", rightPosition, leftPosition);
      return;
    }

    cascadeDownPressed = true;
    stepDescent(descentPosition);
    return;
  }

  if (cascadeLoadStage == CascadeLoadStage::LEAD) {
    // only ever winds the left spool in; never drives it down against a braked right spool
    if (leftPosition >= cascadeLoadLeadTarget - cascadeLoadTolerance) {
      cascadeLeft.brake();
      raisePiston.setValue(Piston::CLOSED);
      clawPiston.setValue(Piston::OPEN);
      cascadeLoadCycles = 0;
      cascadeLoadStage = CascadeLoadStage::SETTLE;
      logMessage(DEBUG, "CASCADE_EVENT,%u,event=LOAD_CLAW_READY,right_pos=%.1f,left_pos=%.1f,offset=%.1f\n",
                 pros::millis(), rightPosition, leftPosition, error);
      return;
    }
    if (++cascadeLoadCycles >= cascadeLoadStageCycles) {
      endLoad("LOAD_TIMEOUT_LEAD", rightPosition, leftPosition);
    }
    return;
  }

  if (cascadeLoadStage == CascadeLoadStage::SETTLE) {
    if (++cascadeLoadCycles >= cascadeLoadSettleCycles) {
      startRebalance(rightPosition, leftPosition);
    }
    return;
  }

  const bool balanced = fabs(rightPosition - cascadeLoadBalanceTarget) <= cascadeLoadTolerance &&
                        fabs(leftPosition - cascadeLoadBalanceTarget) <= cascadeLoadTolerance;
  if (balanced) {
    endLoad("LOAD_DONE", rightPosition, leftPosition);
  } else if (++cascadeLoadCycles >= cascadeLoadStageCycles) {
    endLoad("LOAD_TIMEOUT_REBALANCE", rightPosition, leftPosition);
  }
}

void ScoringMech::calibrateLeft() { calibrateCascade(1); }

void ScoringMech::calibrateRight() { calibrateCascade(-1); }

void ScoringMech::calibrateCascade(int direction) {
  if (cascadeBusy()) {
    return;
  }

  cascadeBottomStage = CascadeBottomStage::NORMAL;
  cascadeDownPressed = false;
  targetCascadeVelocity = 0;
  targetCascadeVoltage = 0;

  if (cascadeCalibrate != direction) {
    logMessage(DEBUG, "CASCADE_EVENT,%u,event=CALIBRATE,dir=%s,right_pos=%.1f,left_pos=%.1f,offset=%.1f\n",
               pros::millis(), direction > 0 ? "LEFT" : "RIGHT", cascadeRight.get_position(),
               cascadeLeft.get_position(), cascadeRight.get_position() - cascadeLeft.get_position());
  }
  cascadeCalibrate = direction;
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
  if (cascadeBusy() || cascadeBottomStage != CascadeBottomStage::NORMAL) {
    return;
  }

  cascadeCalibrate = 0;
  cascadeCalibratePending = false;
  cascadeDownPressed = false;

  const double position = (cascadeLeft.get_position() + cascadeRight.get_position()) / 2;

  int limit = cascadeUpRpm;
  if (position > cascadeTop - cascadeUpTaperZone) {
    const double x = clamp((cascadeTop - position) / cascadeUpTaperZone, 0.0, 1.0);
    limit = cascadeUpFinalRpm + int(x * x * (3.0 - 2.0 * x) * (cascadeUpRpm - cascadeUpFinalRpm));
  }

  const bool slow =
      fabs((cascadeLeft.get_actual_velocity() + cascadeRight.get_actual_velocity()) / 2) < cascadeStallRpm;
  cascadeUpStallCycles = (position > cascadeTop - cascadeUpTaperZone && slow) ? cascadeUpStallCycles + 1 : 0;

  const bool hardTop = max(cascadeLeft.get_position(), cascadeRight.get_position()) >= cascadeHardTop;
  const char *stopReason = hardTop                            ? "HARD_LIMIT"
                           : position >= cascadeTop           ? "TARGET"
                           : cascadeUpStallCycles >= cascadeStallCycles ? "STALL"
                                                               : nullptr;
  if (stopReason) {
    if (!cascadeAtTop) {
      logMessage(DEBUG,
                 "CASCADE_EVENT,%u,event=TOP_STOP,reason=%s,right_pos=%.1f,left_pos=%.1f,right_rpm=%.1f,left_rpm=%.1f,"
                 "right_current_mA=%d,left_current_mA=%d\n",
                 pros::millis(), stopReason, cascadeRight.get_position(), cascadeLeft.get_position(),
                 cascadeRight.get_actual_velocity(), cascadeLeft.get_actual_velocity(), cascadeRight.get_current_draw(),
                 cascadeLeft.get_current_draw());
    }
    cascadeAtTop = true;
  } else if (position < cascadeTop - cascadeTopReleaseZone) {
    cascadeAtTop = false;
    cascadeUpStallCycles = 0;
  }

  targetCascadeVoltage = 0;
  targetCascadeVelocity = min(targetCascadeVelocity + cascadeUpStepRpm, cascadeAtTop ? 0 : max(limit, 0));
}

void ScoringMech::moveCascadeDown() {
  if (cascadeBusy()) {
    return;
  }

  cascadeCalibrate = 0;
  cascadeCalibratePending = false;
  cascadeDownPressed = true;
  if (cascadeBottomStage != CascadeBottomStage::NORMAL) {
    return;
  }

  stepDescent(max(cascadeLeft.get_position(), cascadeRight.get_position()));
}

void ScoringMech::stopCascade() {
  if (cascadeBusy()) {
    return;
  }

  cascadeCalibrate = 0;
  targetCascadeVelocity *= 0.8;
  targetCascadeVoltage = 0;

  const double leftPosition = cascadeLeft.get_position();
  const double rightPosition = cascadeRight.get_position();
  const bool reachedBottom = max(leftPosition, rightPosition) <= cascadeBottomFinishZone;
  if (cascadeDownPressed && cascadeBottomStage == CascadeBottomStage::NORMAL && reachedBottom) {
    startBottomFinish(rightPosition, leftPosition);
  }
  cascadeDownPressed = false;
}

void ScoringMech::moveCascade() {
  const double leftPosition = cascadeLeft.get_position();
  const double rightPosition = cascadeRight.get_position();
  const double error = rightPosition - leftPosition;
  const double average = (leftPosition + rightPosition) / 2;

  updateLoadStage(leftPosition, rightPosition, error);

  if (cascadeCalibrate != 0) {
    cascadeCalibratePending = true;
    cascadeCalibrateIdleCycles = 0;
  } else if (cascadeCalibratePending && !cascadeBusy() && cascadeBottomStage == CascadeBottomStage::NORMAL &&
             ++cascadeCalibrateIdleCycles >= cascadeCalibrateTensionCycles) {
    cascadeCalibratePending = false;
    cascadeCalibrateIdleCycles = 0;
    cascadeBottomStage = CascadeBottomStage::CALIBRATE_TENSION;
    cascadeBottomCycles = 0;
    logMessage(DEBUG, "CASCADE_EVENT,%u,event=CALIBRATE_TENSION,right_pos=%.1f,left_pos=%.1f,offset=%.1f\n",
               pros::millis(), rightPosition, leftPosition, error);
  }

  const bool loadDriving = cascadeLoadStage == CascadeLoadStage::LEAD ||
                           cascadeLoadStage == CascadeLoadStage::SETTLE ||
                           cascadeLoadStage == CascadeLoadStage::REBALANCE;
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
  const bool calibrating = cascadeCalibrate != 0;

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
  } else if (cascadeBottomStage == CascadeBottomStage::CALIBRATE_TENSION) {
    left = cascadeCalibrateTensionVoltage;
    right = cascadeCalibrateTensionVoltage;
  }

  int calibrateLeftRpm = 0;
  int calibrateRightRpm = 0;
  if (calibrating) {
    const double windPosition = cascadeCalibrate > 0 ? leftPosition : rightPosition;
    const double payPosition = cascadeCalibrate > 0 ? rightPosition : leftPosition;
    const bool blocked = windPosition >= cascadeTop || payPosition <= -cascadeCalibrateRange;
    if (!blocked) {
      calibrateLeftRpm = cascadeCalibrate > 0 ? cascadeCalibrateRpm : -cascadeCalibrateRpm;
      calibrateRightRpm = -calibrateLeftRpm;
    }
    if (blocked != cascadeCalibrateBlocked) {
      cascadeCalibrateBlocked = blocked;
      logMessage(DEBUG, "CASCADE_EVENT,%u,event=CALIBRATE_LIMIT,blocked=%d,right_pos=%.1f,left_pos=%.1f,offset=%.1f\n",
                 pros::millis(), blocked ? 1 : 0, rightPosition, leftPosition, error);
    }
  } else {
    cascadeCalibrateBlocked = false;
  }

  const bool shouldHold = !loadDriving && !calibrating && !ascending && !descending &&
                          cascadeBottomStage == CascadeBottomStage::NORMAL && !bottomCoasting;
  const bool atBottom = max(leftPosition, rightPosition) <= cascadeBottomFinishZone;
  const pros::MotorBrake brakeMode =
      bottomCoasting                                     ? pros::MotorBrake::coast
      : cascadeBottomStage != CascadeBottomStage::NORMAL ? pros::MotorBrake::brake
      : loadDriving                                      ? pros::MotorBrake::hold
      : shouldHold && !atBottom                          ? pros::MotorBrake::hold
                                                         : pros::MotorBrake::brake;
  const bool brakeModeChanged =
      cascadeLeft.get_brake_mode() != brakeMode || cascadeRight.get_brake_mode() != brakeMode;
  if (brakeModeChanged) {
    cascadeLeft.set_brake_mode(brakeMode);
    cascadeRight.set_brake_mode(brakeMode);
  }

  const bool moving = cascadeAuto || loadDriving || calibrating || ascending || descending || bottomCoasting ||
                      cascadeBottomStage != CascadeBottomStage::NORMAL;
  const int logInterval = moving ? cascadeLogCycles : cascadeIdleLogCycles;
  if (++cascadeLogCounter >= logInterval || brakeModeChanged) {
    cascadeLogCounter = 0;
    const char *mode = cascadeBottomStage == CascadeBottomStage::BRAKING        ? "BOTTOM_BRAKE"
                       : cascadeBottomStage == CascadeBottomStage::BALANCING    ? "BOTTOM_BALANCE"
                       : cascadeBottomStage == CascadeBottomStage::TENSIONING   ? "BOTTOM_TENSION"
                       : cascadeBottomStage == CascadeBottomStage::CALIBRATE_TENSION ? "CALIBRATE_TENSION"
                       : cascadeLoadStage == CascadeLoadStage::DESCEND          ? "LOAD_DESCEND"
                       : cascadeLoadStage == CascadeLoadStage::LEAD             ? "LOAD_LEAD"
                       : cascadeLoadStage == CascadeLoadStage::SETTLE           ? "LOAD_SETTLE"
                       : cascadeLoadStage == CascadeLoadStage::REBALANCE        ? "LOAD_REBALANCE"
                       : calibrating ? (cascadeCalibrate > 0 ? "CALIBRATE_L" : "CALIBRATE_R")
                       : bottomCoasting                                         ? "BOTTOM_COAST"
                       : cascadeAuto                                            ? "AUTO"
                       : ascending                                              ? "UP"
                       : descending                                             ? "DOWN"
                       : atBottom                                               ? "BOTTOM_IDLE"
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

  if (cascadeLoadStage == CascadeLoadStage::LEAD) {
    cascadeRight.brake();
    cascadeLeft.move_absolute(cascadeLoadLeadTarget, cascadeLoadLeadRpm);
    return;
  }

  if (cascadeLoadStage == CascadeLoadStage::SETTLE) {
    cascadeLeft.brake();
    cascadeRight.brake();
    return;
  }

  if (cascadeLoadStage == CascadeLoadStage::REBALANCE) {
    cascadeLeft.move_absolute(cascadeLoadBalanceTarget, cascadeLoadBalanceRpm);
    cascadeRight.move_absolute(cascadeLoadBalanceTarget, cascadeLoadBalanceRpm);
    return;
  }

  if (cascadeBottomStage != CascadeBottomStage::NORMAL) {
    if (cascadeBottomStage == CascadeBottomStage::BALANCING) {
      // wind only the lower spool until both strings have matching tension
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
    } else if (cascadeBottomStage == CascadeBottomStage::CALIBRATE_TENSION) {
      cascadeLeft.move_voltage(left);
      cascadeRight.move_voltage(right);
      if (++cascadeBottomCycles >= cascadeCalibrateTensionHold) {
        cascadeBottomStage = CascadeBottomStage::NORMAL;
        logMessage(DEBUG, "CASCADE_EVENT,%u,event=CALIBRATE_TENSION_DONE,right_pos=%.1f,left_pos=%.1f,offset=%.1f\n",
                   pros::millis(), rightPosition, leftPosition, error);
      }
    } else {
      cascadeLeft.brake();
      cascadeRight.brake();
      if (++cascadeBottomCycles >= cascadeBottomBrakeCycles) {
        cascadeBottomStage = CascadeBottomStage::BALANCING;
        cascadeBottomCycles = 0;
      }
    }
    return;
  }

  if (calibrating) {
    cascadeLeft.move_velocity(calibrateLeftRpm);
    cascadeRight.move_velocity(calibrateRightRpm);
    return;
  }

  if (bottomCoasting || shouldHold) {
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
