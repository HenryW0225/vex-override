#include "scoringMech.hpp"
#include "barc/log.hpp"
#include "pros/misc.hpp"
#include <algorithm>
#include <cmath>
#include <mutex>

using namespace std;
using namespace barc;

const int cascadeTop = 3310;
const int cascadeHardTop = 3500;
const int cascadeUpRpm = 525;
const int cascadeUpFinalRpm = 250;
const int cascadeUpTaperZone = 300;
const int cascadeUpStepRpm = 200;
const int cascadeUpSyncDeadband = 12;
const double cascadeUpSyncGain = 1.75;
const int cascadeUpSyncMaxRpm = 150;
const int cascadeTopReleaseZone = 100;
const int cascadeStallRpm = 50;
const int cascadeStallCycles = 6;
const int cascadeSkewLimit = 160;

const int cascadeDownMax = 9500;
const int cascadeDownMin = 850;
const int cascadeDownTaperZone = 600;
const int cascadeDownStep = 200;
const int cascadeBottomCoastZone = 25;
const int cascadeBottomLimit = 10;
const int cascadeBottomFinishZone = 15;
const int cascadeBottomStopRpm = 10;
const int cascadeBottomStopConfirmCycles = 5;
const int cascadeBottomTensionVoltage = 1000;
const int cascadeBottomTensionTravelLimit = 50;
const int cascadeBottomTensionTimeoutCycles = 100;
const int cascadeBottomTensionGraceCycles = 10;
const int cascadeBottomTensionOffsetLimit = 35;
const int cascadeBottomResistanceRpm = 10;
const int cascadeBottomResistanceCurrent = 250;
const int cascadeBottomResistanceConfirmCycles = 5;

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

const int cascadeMoveTolerance = 15;
const double cascadeMoveGain = 1.44;
const int cascadeMoveMaxRpm = 380;
const int cascadeMoveMinRpm = 40;
const int cascadeMoveTimeout = 300;
const int cascadeClawCloseLift = 120;
const int cascadeClawCloseLiftZone = 100;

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

// Preserve full speed on the lagging spool and only slow the leading spool.
static int upSyncCorrectionFor(double error, int baseRpm) {
  if (fabs(error) <= cascadeUpSyncDeadband) {
    return 0;
  }

  const int correction = min(int(round((fabs(error) - cascadeUpSyncDeadband) * cascadeUpSyncGain)),
                             min(baseRpm, cascadeUpSyncMaxRpm));
  return error > 0 ? correction : -correction;
}

ScoringMech::ScoringMech(pros::Motor cascadeLeft, pros::Motor cascadeRight, pros::Motor intakeMotor,
                         barc::Piston clawPiston, barc::Piston raisePiston, barc::Piston rollerPiston)
    : cascadeLeft(cascadeLeft), cascadeRight(cascadeRight), intake(intakeMotor), clawPiston(clawPiston),
      raisePiston(raisePiston), rollerPiston(rollerPiston) {}

void ScoringMech::initialize() {
  cascadeLeft.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  cascadeRight.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  intake.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);

  rollerPiston.setValue(true);
  // the autons flip the field toggle on the way out, so boot with the rollers down
  // setMode(Mode::ATTACK);

  cascadeLeft.tare_position();
  cascadeRight.tare_position();

  logMessage(TELEMETRY,
             "CASCADE_CONFIG,port5_side=RIGHT,port6_side=LEFT,up_control=velocity,down_control=voltage,top_deg=%d,"
             "hard_top_deg=%d,up_rpm=%d,up_final_rpm=%d,up_taper_deg=%d,up_step_rpm=%d,top_release_deg=%d,"
             "up_sync_deadband_deg=%d,up_sync_kp=%.2f,up_sync_max_rpm=%d,"
             "stall_rpm=%d,stall_cycles=%d,skew_warning_deg=%d,"
             "down_max_mV=%d,down_min_mV=%d,down_taper_deg=%d,down_step_mV=%d,bottom_coast_deg=%d,bottom_stop_deg=%d,"
             "bottom_finish_zone_deg=%d,bottom_stop_rpm=%d,bottom_stop_confirm_ms=%d,bottom_tension_mV=%d,"
             "bottom_tension_travel_limit_deg=%d,bottom_tension_timeout_ms=%d,bottom_tension_grace_ms=%d,"
             "bottom_tension_offset_limit_deg=%d,"
             "bottom_resistance_rpm=%d,bottom_resistance_current_mA=%d,bottom_resistance_confirm_ms=%d,"
             "balance_zone_deg=%d,balance_deadband_deg=%d,balance_kp=%d,balance_max_mV=%d,"
             "load_lead_deg=%d,load_lead_rpm=%d,load_balance_rpm=%d,load_tolerance_deg=%d,load_descend_max_ms=%d,"
             "load_stage_max_ms=%d,load_settle_ms=%d,load_jam_ms=%d,"
             "moving_telemetry_interval_ms=%d\n",
             cascadeTop, cascadeHardTop, cascadeUpRpm, cascadeUpFinalRpm, cascadeUpTaperZone, cascadeUpStepRpm,
             cascadeTopReleaseZone, cascadeUpSyncDeadband, cascadeUpSyncGain, cascadeUpSyncMaxRpm, cascadeStallRpm,
             cascadeStallCycles, cascadeSkewLimit, cascadeDownMax,
             cascadeDownMin, cascadeDownTaperZone, cascadeDownStep, cascadeBottomCoastZone, cascadeBottomLimit,
             cascadeBottomFinishZone, cascadeBottomStopRpm, cascadeBottomStopConfirmCycles * 10,
             cascadeBottomTensionVoltage, cascadeBottomTensionTravelLimit, cascadeBottomTensionTimeoutCycles * 10,
             cascadeBottomTensionGraceCycles * 10, cascadeBottomTensionOffsetLimit, cascadeBottomResistanceRpm,
             cascadeBottomResistanceCurrent,
             cascadeBottomResistanceConfirmCycles * 10, cascadeBalanceZone, cascadeBalanceDeadband, cascadeBalanceGain,
             cascadeBalanceMax, cascadeLoadLeadTarget, cascadeLoadLeadRpm, cascadeLoadBalanceRpm, cascadeLoadTolerance,
             cascadeLoadDescendCycles * 10, cascadeLoadStageCycles * 10, cascadeLoadSettleCycles * 10,
             cascadeLoadJamCycles * 10, cascadeLogCycles * 10);

  logMessage(TELEMETRY,
             "CASCADE_HEADER,time_ms,mode,target_rpm,target_mV,right_cmd_mV,left_cmd_mV,right_pos_deg,"
             "left_pos_deg,average_pos_deg,spool_offset_deg,correction_mV,right_rpm,left_rpm,right_current_mA,"
             "left_current_mA,right_voltage_mV,left_voltage_mV,right_power_W,left_power_W,right_torque_Nm,"
             "left_torque_Nm,right_eff_pct,left_eff_pct,right_temp_C,left_temp_C,battery_mV,right_brake_mode,"
             "left_brake_mode,right_target_rpm,left_target_rpm,up_sync_correction_rpm\n");
}

void ScoringMech::moveIntake(int voltage) { intake.move(voltage); }

bool ScoringMech::cascadeSkewed() {
  return fabs(cascadeRight.get_position() - cascadeLeft.get_position()) > cascadeSkewLimit;
}

bool ScoringMech::bottomSequenceActive() const {
  return cascadeBottomStage != CascadeBottomStage::IDLE && cascadeBottomStage != CascadeBottomStage::COMPLETE;
}

bool ScoringMech::bottomSafetyStopped() const {
  return (cascadeBottomStage == CascadeBottomStage::BALANCING ||
          cascadeBottomStage == CascadeBottomStage::TENSIONING) &&
         cascadeBottomCycles >= cascadeBottomTensionTimeoutCycles;
}

bool ScoringMech::cascadeBusy() const {
  return cascadeAuto || cascadeLoadStage != CascadeLoadStage::NONE || bottomSequenceActive();
}

bool ScoringMech::finishUpRampDown() {
  if (targetCascadeVelocity > 0)
    targetCascadeVelocity *= 0.8;
  targetCascadeVoltage = 0;
  return targetCascadeVelocity > 0 || cascadeLeft.get_actual_velocity() > 25 || cascadeRight.get_actual_velocity() > 25;
}

void ScoringMech::moveCascadeTo(int position) {
  if (position < 50) {
    lowerCascade();
    return;
  }

  std::lock_guard<pros::RecursiveMutex> lock(cascadeMutex);
  if (bottomSequenceActive()) {
    return;
  }
  resetCascade();
  cascadeTargetPosition = clamp(position, 0, cascadeTop);
  logMessage(DEBUG,
             "CASCADE_EVENT,%u,event=MOVE_TO,target=%d,max_rpm=%d,min_rpm=%d,gain=%.2f,right_pos=%.1f,left_pos=%.1f\n",
             pros::millis(), cascadeTargetPosition, cascadeMoveMaxRpm, cascadeMoveMinRpm, cascadeMoveGain,
             cascadeRight.get_position(), cascadeLeft.get_position());
  cascadeAuto = true;
}

void ScoringMech::moveToLoad() {
  std::lock_guard<pros::RecursiveMutex> lock(cascadeMutex);
  if (bottomSequenceActive()) {
    return;
  }
  logMessage(DEBUG,
             "CASCADE_EVENT,%u,event=LOAD_START,lead_target=%d,lead_rpm=%d,balance_rpm=%d,right_pos=%.1f,"
             "left_pos=%.1f,offset=%.1f\n",
             pros::millis(), cascadeLoadLeadTarget, cascadeLoadLeadRpm, cascadeLoadBalanceRpm,
             cascadeRight.get_position(), cascadeLeft.get_position(),
             cascadeRight.get_position() - cascadeLeft.get_position());

  resetCascade();
  cascadeLoadStage = CascadeLoadStage::DESCEND;
}

// the R2 descent and bottom finish, run to completion without the button
void ScoringMech::lowerCascade() {
  std::lock_guard<pros::RecursiveMutex> lock(cascadeMutex);
  if (bottomSequenceActive()) {
    return;
  }
  logMessage(DEBUG, "CASCADE_EVENT,%u,event=LOWER_START,right_pos=%.1f,left_pos=%.1f\n", pros::millis(),
             cascadeRight.get_position(), cascadeLeft.get_position());

  resetCascade();
  cascadeLoadStage = CascadeLoadStage::DESCEND;
  cascadeLowerOnly = true;
}

void ScoringMech::resetCascade() {
  std::lock_guard<pros::RecursiveMutex> lock(cascadeMutex);
  cascadeAuto = false;
  cascadeAutoCycles = 0;
  cascadeAutoStallCycles = 0;
  cascadeClawLiftArmed = false;
  cascadeClawLiftPending = false;
  cascadeLowerOnly = false;
  cascadeLoadStage = CascadeLoadStage::NONE;
  cascadeLoadCycles = 0;
  cascadeLoadStallCycles = 0;
  cascadeBottomStage = CascadeBottomStage::IDLE;
  cascadeBottomCycles = 0;
  cascadeBottomLeftResistanceCycles = 0;
  cascadeBottomRightResistanceCycles = 0;
  cascadeBottomLeftStart = 0;
  cascadeBottomRightStart = 0;
  cascadeDownPressed = false;
  cascadeAtTop = false;
  cascadeUpStallCycles = 0;
  targetCascadeVelocity = 0;
  targetCascadeVoltage = 0;
  cascadeLeft.brake();
  cascadeRight.brake();
}

// re-zero both encoders against the physical bottom, since they only tare at brain boot
void ScoringMech::zeroCascade() {
  std::lock_guard<pros::RecursiveMutex> lock(cascadeMutex);
  logMessage(DEBUG, "CASCADE_EVENT,%u,event=ZERO,right_pos=%.1f,left_pos=%.1f,offset=%.1f\n", pros::millis(),
             cascadeRight.get_position(), cascadeLeft.get_position(),
             cascadeRight.get_position() - cascadeLeft.get_position());

  resetCascade();
  cascadeLeft.tare_position();
  cascadeRight.tare_position();
}

// blocks until the cascade finishes, ticking it here only when the background task isn't already
void ScoringMech::waitForCascade(int timeoutMs) {
  const uint32_t start = pros::millis();
  while (true) {
    {
      std::lock_guard<pros::RecursiveMutex> lock(cascadeMutex);
      if (!cascadeTaskEnabled) {
        moveCascade();
      }
      if (!cascadeBusy() || pros::millis() - start >= uint32_t(timeoutMs)) {
        return;
      }
    }
    pros::delay(10);
  }
}

// autonomous never reaches the opcontrol loop, so this ticks moveCascade in the background instead
void ScoringMech::startCascadeTask() {
  std::lock_guard<pros::RecursiveMutex> lock(cascadeMutex);
  cascadeTaskEnabled = true;
  if (cascadeTask != nullptr) {
    return;
  }
  cascadeTask = new pros::Task{[this] {
    uint32_t last = pros::millis();
    while (true) {
      {
        std::lock_guard<pros::RecursiveMutex> lock(cascadeMutex);
        if (cascadeTaskEnabled) {
          moveCascade();
        }
      }
      pros::c::task_delay_until(&last, 10);
    }
  }};
}

// the task is paused rather than removed, since removing it mid-tick could strand a motor port lock
void ScoringMech::stopCascadeTask() {
  std::lock_guard<pros::RecursiveMutex> lock(cascadeMutex);
  cascadeTaskEnabled = false;
}

void ScoringMech::endLoad(const char *reason) {
  cascadeLoadStage = CascadeLoadStage::NONE;
  cascadeLoadCycles = 0;
  cascadeLowerOnly = false;
  targetCascadeVelocity = 0;
  targetCascadeVoltage = 0;
  cascadeLeft.brake();
  cascadeRight.brake();
  const double rightPosition = cascadeRight.get_position();
  const double leftPosition = cascadeLeft.get_position();
  logMessage(DEBUG, "CASCADE_EVENT,%u,event=%s,right_pos=%.1f,left_pos=%.1f,offset=%.1f\n", pros::millis(), reason,
             rightPosition, leftPosition, rightPosition - leftPosition);
}

bool ScoringMech::updateBottomFinish(double leftPosition, double rightPosition) {
  const double bottomPosition = max(leftPosition, rightPosition);
  if (cascadeBottomStage == CascadeBottomStage::IDLE && cascadeDownPressed &&
      bottomPosition <= cascadeBottomCoastZone) {
    cascadeBottomStage = CascadeBottomStage::WAITING_FOR_STOP;
  }

  if (cascadeBottomStage == CascadeBottomStage::WAITING_FOR_STOP) {
    const bool stopped = fabs(cascadeLeft.get_actual_velocity()) <= cascadeBottomStopRpm &&
                         fabs(cascadeRight.get_actual_velocity()) <= cascadeBottomStopRpm;
    cascadeBottomCycles = stopped ? min(cascadeBottomCycles + 1, cascadeBottomStopConfirmCycles + 1) : 0;
    if (cascadeBottomCycles >= cascadeBottomStopConfirmCycles) {
      cascadeBottomStage = CascadeBottomStage::BALANCING;
      cascadeBottomCycles = 0;
      cascadeBottomLeftResistanceCycles = 0;
      cascadeBottomRightResistanceCycles = 0;
      cascadeBottomLeftStart = leftPosition;
      cascadeBottomRightStart = rightPosition;
      cascadeDownPressed = false;
      targetCascadeVelocity = 0;
      targetCascadeVoltage = 0;
      driveCascadeVoltage(0, 0);
      logMessage(DEBUG, "CASCADE_EVENT,%u,event=BOTTOM_BALANCE_START,right_pos=%.1f,left_pos=%.1f,offset=%.1f\n",
                 pros::millis(), rightPosition, leftPosition, rightPosition - leftPosition);
    }
  } else if (cascadeBottomStage == CascadeBottomStage::IDLE) {
    cascadeBottomCycles = 0;
  }

  if (cascadeBottomStage == CascadeBottomStage::BALANCING) {
    if (balanceBottomSpools(leftPosition, rightPosition)) {
      cascadeBottomStage = CascadeBottomStage::TENSIONING;
      cascadeBottomCycles = 0;
      cascadeBottomLeftResistanceCycles = 0;
      cascadeBottomRightResistanceCycles = 0;
      cascadeBottomLeftStart = leftPosition;
      cascadeBottomRightStart = rightPosition;
      driveCascadeVoltage(0, 0);
      logMessage(DEBUG, "CASCADE_EVENT,%u,event=BOTTOM_BALANCE_DONE,right_pos=%.1f,left_pos=%.1f,offset=%.1f\n",
                 pros::millis(), rightPosition, leftPosition, rightPosition - leftPosition);
      logMessage(DEBUG, "CASCADE_EVENT,%u,event=BOTTOM_TENSION_START,right_pos=%.1f,left_pos=%.1f,offset=%.1f\n",
                 pros::millis(), rightPosition, leftPosition, rightPosition - leftPosition);
    }
    return true;
  }

  if (cascadeBottomStage != CascadeBottomStage::TENSIONING) {
    return false;
  }

  tensionBottomSpools(leftPosition, rightPosition);

  return true;
}

bool ScoringMech::balanceBottomSpools(double leftPosition, double rightPosition) {
  if (cascadeBottomCycles >= cascadeBottomTensionTimeoutCycles) {
    driveCascadeVoltage(0, 0);
    return false;
  }

  const bool leftAtZero = fabs(leftPosition) <= cascadeBalanceDeadband;
  const bool rightAtZero = fabs(rightPosition) <= cascadeBalanceDeadband;
  if (leftAtZero && rightAtZero) {
    return true;
  }

  const bool timedOut = ++cascadeBottomCycles >= cascadeBottomTensionTimeoutCycles;
  const bool wouldUnspool = leftPosition + rightPosition > 2 * cascadeBalanceDeadband;
  if (timedOut || wouldUnspool) {
    logMessage(DEBUG,
               "CASCADE_EVENT,%u,event=BOTTOM_SAFETY_STOP,reason=%s,right_pos=%.1f,left_pos=%.1f,offset=%.1f\n",
               pros::millis(), wouldUnspool ? "BALANCE_WOULD_UNSPOOL" : "BALANCE_TIMEOUT", rightPosition,
               leftPosition, rightPosition - leftPosition);
    cascadeBottomCycles = cascadeBottomTensionTimeoutCycles;
    driveCascadeVoltage(0, 0);
    return false;
  }

  int leftCommand = 0;
  int rightCommand = 0;
  if (leftPosition > cascadeBalanceDeadband) {
    leftCommand = -cascadeBottomTensionVoltage;
    rightCommand = cascadeBottomTensionVoltage;
  } else if (rightPosition > cascadeBalanceDeadband) {
    leftCommand = cascadeBottomTensionVoltage;
    rightCommand = -cascadeBottomTensionVoltage;
  } else {
    leftCommand = leftPosition < -cascadeBalanceDeadband ? cascadeBottomTensionVoltage : 0;
    rightCommand = rightPosition < -cascadeBalanceDeadband ? cascadeBottomTensionVoltage : 0;
  }

  driveCascadeVoltage(leftCommand, rightCommand);
  return false;
}

void ScoringMech::tensionBottomSpools(double leftPosition, double rightPosition) {
  if (cascadeBottomCycles >= cascadeBottomTensionTimeoutCycles) {
    driveCascadeVoltage(0, 0);
    return;
  }

  const bool travelExceeded = leftPosition - cascadeBottomLeftStart > cascadeBottomTensionTravelLimit ||
                              rightPosition - cascadeBottomRightStart > cascadeBottomTensionTravelLimit;
  const bool timedOut = ++cascadeBottomCycles >= cascadeBottomTensionTimeoutCycles;
  if (travelExceeded || timedOut) {
    logMessage(DEBUG,
               "CASCADE_EVENT,%u,event=BOTTOM_SAFETY_STOP,reason=%s,right_pos=%.1f,left_pos=%.1f,right_rpm=%.1f,"
               "left_rpm=%.1f\n",
               pros::millis(), travelExceeded ? "TENSION_TRAVEL" : "TENSION_TIMEOUT", rightPosition, leftPosition,
               cascadeRight.get_actual_velocity(), cascadeLeft.get_actual_velocity());
    cascadeBottomCycles = cascadeBottomTensionTimeoutCycles;
    driveCascadeVoltage(0, 0);
    return;
  }

  const bool checkResistance = cascadeBottomCycles >= cascadeBottomTensionGraceCycles;
  if (checkResistance && cascadeBottomLeftResistanceCycles < cascadeBottomResistanceConfirmCycles) {
    cascadeBottomLeftResistanceCycles =
        fabs(cascadeLeft.get_actual_velocity()) <= cascadeBottomResistanceRpm &&
                cascadeLeft.get_current_draw() >= cascadeBottomResistanceCurrent
            ? cascadeBottomLeftResistanceCycles + 1
            : 0;
  }
  if (checkResistance && cascadeBottomRightResistanceCycles < cascadeBottomResistanceConfirmCycles) {
    cascadeBottomRightResistanceCycles =
        fabs(cascadeRight.get_actual_velocity()) <= cascadeBottomResistanceRpm &&
                cascadeRight.get_current_draw() >= cascadeBottomResistanceCurrent
            ? cascadeBottomRightResistanceCycles + 1
            : 0;
  }

  const bool leftTensioned = cascadeBottomLeftResistanceCycles >= cascadeBottomResistanceConfirmCycles;
  const bool rightTensioned = cascadeBottomRightResistanceCycles >= cascadeBottomResistanceConfirmCycles;
  if (leftTensioned && rightTensioned) {
    if (fabs(rightPosition - leftPosition) > cascadeBottomTensionOffsetLimit) {
      logMessage(DEBUG,
                 "CASCADE_EVENT,%u,event=BOTTOM_SAFETY_STOP,reason=TENSION_OFFSET,right_pos=%.1f,left_pos=%.1f,"
                 "offset=%.1f\n",
                 pros::millis(), rightPosition, leftPosition, rightPosition - leftPosition);
      cascadeBottomCycles = cascadeBottomTensionTimeoutCycles;
      driveCascadeVoltage(0, 0);
      return;
    }
    finishBottom(leftPosition, rightPosition);
    return;
  }

  driveCascadeVoltage(leftTensioned ? 0 : cascadeBottomTensionVoltage,
                      rightTensioned ? 0 : cascadeBottomTensionVoltage);
}

void ScoringMech::finishBottom(double leftPosition, double rightPosition) {
  const bool leftTensioned = cascadeBottomLeftResistanceCycles >= cascadeBottomResistanceConfirmCycles;
  const bool rightTensioned = cascadeBottomRightResistanceCycles >= cascadeBottomResistanceConfirmCycles;
  cascadeLeft.brake();
  cascadeRight.brake();
  cascadeBottomStage = CascadeBottomStage::COMPLETE;
  logMessage(DEBUG,
             "CASCADE_EVENT,%u,event=BOTTOM_FINISH_DONE,reason=TENSIONED,right_tensioned=%d,left_tensioned=%d,"
             "right_pos=%.1f,left_pos=%.1f,offset=%.1f\n",
             pros::millis(), rightTensioned ? 1 : 0, leftTensioned ? 1 : 0, rightPosition, leftPosition,
             rightPosition - leftPosition);
  cascadeLeft.tare_position();
  cascadeRight.tare_position();
}

void ScoringMech::stepDescent(double position) {
  targetCascadeVelocity = 0;
  targetCascadeVoltage =
      position <= cascadeBottomCoastZone ? 0 : max(targetCascadeVoltage - cascadeDownStep, downLimitFor(position));
}

void ScoringMech::updateRebalance() {
  const double leftPosition = cascadeLeft.get_position();
  const double rightPosition = cascadeRight.get_position();
  const bool balanced = fabs(rightPosition - cascadeLoadBalanceTarget) <= cascadeLoadTolerance &&
                        fabs(leftPosition - cascadeLoadBalanceTarget) <= cascadeLoadTolerance;
  if (balanced || ++cascadeLoadCycles >= cascadeLoadStageCycles) {
    endLoad(balanced ? "LOAD_DONE" : "LOAD_TIMEOUT_REBALANCE");
    return;
  }
  cascadeLeft.move_absolute(cascadeLoadBalanceTarget, cascadeLoadBalanceRpm);
  cascadeRight.move_absolute(cascadeLoadBalanceTarget, cascadeLoadBalanceRpm);
}

void ScoringMech::updateLoadStage(double leftPosition, double rightPosition, double error) {
  switch (cascadeLoadStage) {
  case CascadeLoadStage::NONE:
    return;
  case CascadeLoadStage::DESCEND: {
    // wait for the shared bottom tension sequence before raising to the load position
    if (bottomSequenceActive()) {
      return;
    }

    const double descentPosition = max(leftPosition, rightPosition);
    const bool stopped = fabs(cascadeLeft.get_actual_velocity()) < cascadeStallRpm &&
                         fabs(cascadeRight.get_actual_velocity()) < cascadeStallRpm;

    if (cascadeBottomStage == CascadeBottomStage::COMPLETE) {
      cascadeDownPressed = false;
      cascadeBottomStage = CascadeBottomStage::IDLE;
      if (cascadeLowerOnly) {
        endLoad("LOWER_DONE");
        return;
      }
      cascadeLoadCycles = 0;
      cascadeLoadStage = CascadeLoadStage::LEAD;
      break;
    }

    // stopped higher up under real down voltage means something is jammed: stop pulling string off the spools
    cascadeLoadStallCycles = (stopped && targetCascadeVoltage <= -cascadeDownMin) ? cascadeLoadStallCycles + 1 : 0;
    if (cascadeLoadStallCycles >= cascadeLoadJamCycles || ++cascadeLoadCycles >= cascadeLoadDescendCycles) {
      cascadeDownPressed = false;
      endLoad(cascadeLowerOnly ? "LOWER_TIMEOUT" : "LOAD_TIMEOUT_DESCEND");
      return;
    }

    cascadeDownPressed = true;
    stepDescent(descentPosition);
    return;
  }
  case CascadeLoadStage::LEAD:
    // only ever winds the left spool in; never drives it down against a braked right spool
    if (leftPosition >= cascadeLoadLeadTarget - cascadeLoadTolerance) {
      raisePiston.setValue(Piston::CLOSED);
      clawPiston.setValue(Piston::OPEN);
      cascadeLoadCycles = 0;
      cascadeLoadStage = CascadeLoadStage::SETTLE;
      logMessage(DEBUG, "CASCADE_EVENT,%u,event=LOAD_CLAW_READY,right_pos=%.1f,left_pos=%.1f,offset=%.1f\n",
                 pros::millis(), rightPosition, leftPosition, error);
    } else if (++cascadeLoadCycles >= cascadeLoadStageCycles) {
      endLoad("LOAD_TIMEOUT_LEAD");
    }
    break;
  case CascadeLoadStage::SETTLE:
    if (++cascadeLoadCycles >= cascadeLoadSettleCycles) {
      cascadeLoadBalanceTarget = max((rightPosition + leftPosition) / 2, 0.0);
      cascadeLoadCycles = 0;
      cascadeLoadStage = CascadeLoadStage::REBALANCE;
      logMessage(DEBUG, "CASCADE_EVENT,%u,event=REBALANCE_START,target=%.1f,right_pos=%.1f,left_pos=%.1f,offset=%.1f\n",
                 pros::millis(), cascadeLoadBalanceTarget, rightPosition, leftPosition, error);
      updateRebalance();
      return;
    }
    break;
  case CascadeLoadStage::REBALANCE:
    updateRebalance();
    return;
  }

  if (cascadeLoadStage == CascadeLoadStage::LEAD) {
    cascadeRight.brake();
    cascadeLeft.move_absolute(cascadeLoadLeadTarget, cascadeLoadLeadRpm);
  } else {
    cascadeLeft.brake();
    cascadeRight.brake();
  }
}

void ScoringMech::toggleClaw() {
  std::lock_guard<pros::RecursiveMutex> lock(cascadeMutex);
  clawPiston.toggle();
  const bool open = clawPiston.getValue();
  const bool cascadeAtBottom = max(cascadeLeft.get_position(), cascadeRight.get_position()) <= cascadeClawCloseLiftZone;
  cascadeClawLiftArmed = !open && cascadeAtBottom;
  logMessage(DEBUG, "CASCADE_EVENT,%u,event=CLAW,open=%d\n", pros::millis(), open ? 1 : 0);
}

void ScoringMech::setClaw(bool open) {
  std::lock_guard<pros::RecursiveMutex> lock(cascadeMutex);
  clawPiston.setValue(open);
  logMessage(DEBUG, "CASCADE_EVENT,%u,event=CLAW,open=%d\n", pros::millis(), open ? 1 : 0);
}

void ScoringMech::releaseClawButton() {
  std::lock_guard<pros::RecursiveMutex> lock(cascadeMutex);
  if (!cascadeClawLiftArmed) {
    return;
  }
  cascadeClawLiftArmed = false;
  cascadeClawLiftPending = true;
}

void ScoringMech::toggleRaise() {
  std::lock_guard<pros::RecursiveMutex> lock(cascadeMutex);
  raisePiston.toggle();
  logMessage(DEBUG, "CASCADE_EVENT,%u,event=RAISE,open=%d\n", pros::millis(), raisePiston.getValue() ? 1 : 0);
}

void ScoringMech::setRaise(bool open) {
  std::lock_guard<pros::RecursiveMutex> lock(cascadeMutex);
  raisePiston.setValue(open);
  logMessage(DEBUG, "CASCADE_EVENT,%u,event=RAISE,open=%d\n", pros::millis(), open ? 1 : 0);
}

void ScoringMech::toggleRollers() {
  std::lock_guard<pros::RecursiveMutex> lock(cascadeMutex);
  rollerPiston.toggle();
  logMessage(DEBUG, "PASSIVE_ROLLERS,active=%d\n", rollerPiston.getValue() ? 1 : 0);
}

// rollers down engage the field toggles; the raise piston up is what lets the claw take pins
void ScoringMech::setMode(Mode newMode) {
  std::lock_guard<pros::RecursiveMutex> lock(cascadeMutex);
  mode = newMode;
  rollerPiston.setValue(mode == Mode::SCORING);
  raisePiston.setValue(mode == Mode::SCORING);
  logMessage(DEBUG, "CASCADE_EVENT,%u,event=MODE,mode=%s,rollers_down=%d,raise_up=%d\n", pros::millis(),
             mode == Mode::ATTACK ? "ATTACK" : "SCORING", rollerPiston.getValue() ? 1 : 0,
             raisePiston.getValue() ? 1 : 0);
}

// both modes start from an empty claw and a lowered cascade
void ScoringMech::switchMode() {
  std::lock_guard<pros::RecursiveMutex> lock(cascadeMutex);
  if (bottomSequenceActive()) {
    return;
  }
  setMode(mode == Mode::ATTACK ? Mode::SCORING : Mode::ATTACK);
  setClaw(true);
  lowerCascade();
}

void ScoringMech::moveCascadeUp() {
  std::lock_guard<pros::RecursiveMutex> lock(cascadeMutex);
  if (bottomSafetyStopped()) {
    cascadeBottomStage = CascadeBottomStage::IDLE;
    cascadeBottomCycles = 0;
    cascadeDownPressed = false;
  }
  if (cascadeBusy()) {
    return;
  }

  if (cascadeDownPressed && max(cascadeLeft.get_position(), cascadeRight.get_position()) <= cascadeBottomCoastZone) {
    return;
  }

  stepAscent(cascadeUpRpm);
}

// shared by R1 and moveCascadeTo: ramps velocity up, tapers into the top, and stops on skew, stall, or the top
void ScoringMech::stepAscent(int maxRpm) {
  if (cascadeSkewed()) {
    targetCascadeVelocity = 0;
    targetCascadeVoltage = 0;
    return;
  }

  cascadeDownPressed = false;
  cascadeBottomStage = CascadeBottomStage::IDLE;

  const double position = (cascadeLeft.get_position() + cascadeRight.get_position()) / 2;

  int limit = maxRpm;
  if (position > cascadeTop - cascadeUpTaperZone) {
    const double x = clamp((cascadeTop - position) / cascadeUpTaperZone, 0.0, 1.0);
    limit = min(limit, cascadeUpFinalRpm + int(x * x * (3.0 - 2.0 * x) * (cascadeUpRpm - cascadeUpFinalRpm)));
  }

  const bool slow =
      fabs((cascadeLeft.get_actual_velocity() + cascadeRight.get_actual_velocity()) / 2) < cascadeStallRpm;
  cascadeUpStallCycles = (position > cascadeTop - cascadeUpTaperZone && slow) ? cascadeUpStallCycles + 1 : 0;

  const bool hardTop = max(cascadeLeft.get_position(), cascadeRight.get_position()) >= cascadeHardTop;
  const bool bothAtTarget = min(cascadeLeft.get_position(), cascadeRight.get_position()) >= cascadeTop;
  const char *stopReason = hardTop                                      ? "HARD_LIMIT"
                           : bothAtTarget                               ? "TARGET"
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
  std::lock_guard<pros::RecursiveMutex> lock(cascadeMutex);
  if (cascadeBusy() || cascadeBottomStage == CascadeBottomStage::COMPLETE) {
    return;
  }

  // Only wait for an upward move to settle. Once descent has started,
  // keep building the downward voltage instead of resetting it every loop.
  if (targetCascadeVoltage == 0 && finishUpRampDown()) {
    return;
  }

  cascadeDownPressed = true;
  stepDescent(max(cascadeLeft.get_position(), cascadeRight.get_position()));
}

void ScoringMech::stopCascade() {
  std::lock_guard<pros::RecursiveMutex> lock(cascadeMutex);
  if (bottomSafetyStopped()) {
    cascadeBottomStage = CascadeBottomStage::IDLE;
    cascadeBottomCycles = 0;
    cascadeDownPressed = false;
    return;
  }
  if (cascadeBusy()) {
    return;
  }

  finishUpRampDown();

  // Once descent reaches the coast zone, finish the bottom sequence even if
  // the driver releases R2 before both spools have stopped.
  const double bottomPosition = max(cascadeLeft.get_position(), cascadeRight.get_position());
  if (cascadeDownPressed && cascadeBottomStage != CascadeBottomStage::COMPLETE &&
      bottomPosition <= cascadeBottomCoastZone) {
    return;
  }

  cascadeDownPressed = false;
  cascadeBottomStage = CascadeBottomStage::IDLE;
  cascadeBottomCycles = 0;
}

void ScoringMech::updateAutomaticMove(double leftPosition, double rightPosition, double average) {
  if (!cascadeAuto) {
    return;
  }

  if (++cascadeAutoCycles >= cascadeMoveTimeout) {
    endAutomaticMove("MOVE_TIMEOUT", leftPosition, rightPosition);
    return;
  }

  const double remaining = cascadeTargetPosition - average;
  if (fabs(remaining) <= cascadeMoveTolerance) {
    // settle like a released R1 before holding, instead of cutting straight to zero
    if (!finishUpRampDown()) {
      endAutomaticMove("MOVE_DONE", leftPosition, rightPosition);
    }
    return;
  }

  if (remaining > 0) {
    if (cascadeSkewed() || cascadeAtTop) {
      endAutomaticMove(cascadeAtTop ? "MOVE_TOP_STOP" : "MOVE_SKEWED", leftPosition, rightPosition);
      return;
    }
    stepAscent(clamp(int(remaining * cascadeMoveGain), cascadeMoveMinRpm, cascadeMoveMaxRpm));
    return;
  }

  // descend under voltage like R2, so the spools never unwind faster than the stages fall
  if (targetCascadeVoltage == 0 && finishUpRampDown()) {
    return;
  }

  const bool stopped = fabs(cascadeLeft.get_actual_velocity()) <= cascadeBottomStopRpm &&
                       fabs(cascadeRight.get_actual_velocity()) <= cascadeBottomStopRpm;
  cascadeAutoStallCycles = (stopped && targetCascadeVoltage <= -cascadeDownMin) ? cascadeAutoStallCycles + 1 : 0;
  if (cascadeAutoStallCycles >= cascadeLoadJamCycles) {
    endAutomaticMove("MOVE_JAMMED", leftPosition, rightPosition);
    return;
  }

  // the bottom taper, applied to both the bottom and the target, so every downward stop is approached the same way
  targetCascadeVelocity = 0;
  targetCascadeVoltage = max({targetCascadeVoltage - cascadeDownStep, downLimitFor(max(leftPosition, rightPosition)),
                              downLimitFor(-remaining)});
}

void ScoringMech::endAutomaticMove(const char *reason, double leftPosition, double rightPosition) {
  cascadeAuto = false;
  targetCascadeVelocity = 0;
  targetCascadeVoltage = 0;
  logMessage(DEBUG, "CASCADE_EVENT,%u,event=%s,target=%d,right_pos=%.1f,left_pos=%.1f,offset=%.1f,elapsed_ms=%d\n",
             pros::millis(), reason, cascadeTargetPosition, rightPosition, leftPosition, rightPosition - leftPosition,
             cascadeAutoCycles * 10);
}

void ScoringMech::driveCascadeVoltage(int leftVoltage, int rightVoltage) {
  if (leftVoltage == 0)
    cascadeLeft.brake();
  else
    cascadeLeft.move_voltage(leftVoltage);
  if (rightVoltage == 0)
    cascadeRight.brake();
  else
    cascadeRight.move_voltage(rightVoltage);
}

void ScoringMech::updateCascadeTelemetry(double leftPosition, double rightPosition, int rightCommand, int leftCommand,
                                         int correction, int rightTargetRpm, int leftTargetRpm, int upSyncCorrection,
                                         bool bottomCoasting, bool brakeModeChanged) {
  const bool loadDriving = cascadeLoadStage == CascadeLoadStage::LEAD || cascadeLoadStage == CascadeLoadStage::SETTLE ||
                           cascadeLoadStage == CascadeLoadStage::REBALANCE;
  const bool velocityMoving = targetCascadeVelocity != 0;
  const bool descending = targetCascadeVoltage < 0;
  const bool moving = cascadeAuto || loadDriving || velocityMoving || descending || bottomCoasting ||
                      cascadeBottomStage == CascadeBottomStage::BALANCING ||
                      cascadeBottomStage == CascadeBottomStage::TENSIONING;
  const bool periodicLog = moving && ++cascadeLogCounter >= cascadeLogCycles;
  if (currentLevel < TELEMETRY || (!periodicLog && !brakeModeChanged)) {
    return;
  }

  const double average = (leftPosition + rightPosition) / 2;
  const double error = rightPosition - leftPosition;
  if (cascadeBottomStage == CascadeBottomStage::BALANCING) {
    if (leftPosition + rightPosition > 2 * cascadeBalanceDeadband) {
      leftCommand = 0;
      rightCommand = 0;
    } else if (leftPosition > cascadeBalanceDeadband) {
      leftCommand = -cascadeBottomTensionVoltage;
      rightCommand = cascadeBottomTensionVoltage;
    } else if (rightPosition > cascadeBalanceDeadband) {
      leftCommand = cascadeBottomTensionVoltage;
      rightCommand = -cascadeBottomTensionVoltage;
    } else {
      leftCommand = leftPosition < -cascadeBalanceDeadband ? cascadeBottomTensionVoltage : 0;
      rightCommand = rightPosition < -cascadeBalanceDeadband ? cascadeBottomTensionVoltage : 0;
    }
  } else if (cascadeBottomStage == CascadeBottomStage::TENSIONING) {
    leftCommand =
        cascadeBottomLeftResistanceCycles >= cascadeBottomResistanceConfirmCycles ? 0 : cascadeBottomTensionVoltage;
    rightCommand =
        cascadeBottomRightResistanceCycles >= cascadeBottomResistanceConfirmCycles ? 0 : cascadeBottomTensionVoltage;
  }

  cascadeLogCounter = 0;
  const bool atBottom = max(leftPosition, rightPosition) <= cascadeBottomFinishZone;
  const char *mode = cascadeBottomStage == CascadeBottomStage::BALANCING    ? "BOTTOM_BALANCE"
                     : cascadeBottomStage == CascadeBottomStage::TENSIONING ? "BOTTOM_TENSION"
                     : cascadeLoadStage == CascadeLoadStage::DESCEND        ? (cascadeLowerOnly ? "LOWER" : "LOAD_DESCEND")
                     : cascadeLoadStage == CascadeLoadStage::LEAD           ? "LOAD_LEAD"
                     : cascadeLoadStage == CascadeLoadStage::SETTLE         ? "LOAD_SETTLE"
                     : cascadeLoadStage == CascadeLoadStage::REBALANCE      ? "LOAD_REBALANCE"
                     : cascadeAuto                                          ? "AUTO"
                     : velocityMoving                                       ? "UP"
                     : descending                                           ? "DOWN"
                     : bottomCoasting                                       ? "BOTTOM_COAST"
                     : atBottom                                             ? "BOTTOM_IDLE"
                                                                            : "HOLD";

  logMessage(TELEMETRY,
             "CASCADE_DATA,%u,%s,%d,%d,%d,%d,%.1f,%.1f,%.1f,%.1f,%d,%.1f,%.1f,%d,%d,%d,%d,%.2f,%.2f,%.2f,%.2f,"
             "%.0f,%.0f,%.1f,%.1f,%d,%d,%d,%d,%d,%d\n",
             pros::millis(), mode, targetCascadeVelocity, targetCascadeVoltage, rightCommand, leftCommand,
             rightPosition, leftPosition, average, error, correction, cascadeRight.get_actual_velocity(),
             cascadeLeft.get_actual_velocity(), cascadeRight.get_current_draw(), cascadeLeft.get_current_draw(),
             cascadeRight.get_voltage(), cascadeLeft.get_voltage(), cascadeRight.get_power(), cascadeLeft.get_power(),
             cascadeRight.get_torque(), cascadeLeft.get_torque(), cascadeRight.get_efficiency(),
             cascadeLeft.get_efficiency(), cascadeRight.get_temperature(), cascadeLeft.get_temperature(),
             pros::battery::get_voltage(), static_cast<int>(cascadeRight.get_brake_mode()),
             static_cast<int>(cascadeLeft.get_brake_mode()), rightTargetRpm, leftTargetRpm, upSyncCorrection);
}

void ScoringMech::moveCascade() {
  std::lock_guard<pros::RecursiveMutex> lock(cascadeMutex);
  const double leftPosition = cascadeLeft.get_position();
  const double rightPosition = cascadeRight.get_position();
  const double error = rightPosition - leftPosition;
  const double average = (leftPosition + rightPosition) / 2;

  if (cascadeClawLiftPending && !cascadeBusy() && !cascadeDownPressed && targetCascadeVelocity == 0 &&
      targetCascadeVoltage == 0) {
    cascadeClawLiftPending = false;
    moveCascadeTo(int(round(average)) + cascadeClawCloseLift);
  }

  updateLoadStage(leftPosition, rightPosition, error);
  const bool loadHandled = cascadeLoadStage != CascadeLoadStage::NONE && cascadeLoadStage != CascadeLoadStage::DESCEND;
  const bool bottomHandled = updateBottomFinish(leftPosition, rightPosition);
  updateAutomaticMove(leftPosition, rightPosition, average);

  const bool descending = targetCascadeVoltage < 0;
  const bool velocityMoving = targetCascadeVelocity != 0;
  const int upSyncCorrection = velocityMoving ? upSyncCorrectionFor(error, targetCascadeVelocity) : 0;
  int rightTargetRpm = velocityMoving ? targetCascadeVelocity : 0;
  int leftTargetRpm = velocityMoving ? targetCascadeVelocity : 0;
  if (upSyncCorrection > 0) {
    rightTargetRpm -= upSyncCorrection;
  } else if (upSyncCorrection < 0) {
    leftTargetRpm += upSyncCorrection;
  }
  if (rightPosition >= cascadeTop) {
    rightTargetRpm = 0;
  }
  if (leftPosition >= cascadeTop) {
    leftTargetRpm = 0;
  }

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

  const bool loadDriving = cascadeLoadStage == CascadeLoadStage::LEAD || cascadeLoadStage == CascadeLoadStage::SETTLE ||
                           cascadeLoadStage == CascadeLoadStage::REBALANCE;
  const bool bottomCoasting = cascadeBottomStage == CascadeBottomStage::WAITING_FOR_STOP &&
                               cascadeBottomCycles < cascadeBottomStopConfirmCycles;
  const bool shouldHold = !loadDriving && !velocityMoving && !descending &&
                          cascadeBottomStage != CascadeBottomStage::BALANCING &&
                          cascadeBottomStage != CascadeBottomStage::TENSIONING && !bottomCoasting;
  const bool atBottom = max(leftPosition, rightPosition) <= cascadeBottomFinishZone;
  const bool bottomFinishing =
      cascadeBottomStage == CascadeBottomStage::BALANCING || cascadeBottomStage == CascadeBottomStage::TENSIONING;
  const pros::MotorBrake brakeMode = bottomCoasting            ? pros::MotorBrake::coast
                                     : bottomFinishing         ? pros::MotorBrake::brake
                                     : loadDriving             ? pros::MotorBrake::hold
                                     : shouldHold && !atBottom ? pros::MotorBrake::hold
                                                               : pros::MotorBrake::brake;
  const bool brakeModeChanged = cascadeLeft.get_brake_mode() != brakeMode || cascadeRight.get_brake_mode() != brakeMode;
  if (brakeModeChanged) {
    cascadeLeft.set_brake_mode(brakeMode);
    cascadeRight.set_brake_mode(brakeMode);
  }

  updateCascadeTelemetry(leftPosition, rightPosition, right, left, correction, rightTargetRpm, leftTargetRpm,
                         upSyncCorrection, bottomCoasting, brakeModeChanged);

  if (bottomHandled || loadHandled) {
    return;
  }

  if (bottomCoasting || shouldHold) {
    cascadeLeft.brake();
    cascadeRight.brake();
    return;
  }

  if (velocityMoving) {
    if (leftTargetRpm > 0)
      cascadeLeft.move_velocity(leftTargetRpm);
    else
      cascadeLeft.brake();
    if (rightTargetRpm > 0)
      cascadeRight.move_velocity(rightTargetRpm);
    else
      cascadeRight.brake();
    return;
  }

  driveCascadeVoltage(left, right);
}
