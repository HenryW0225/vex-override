#include "barc/scoringMech.hpp"
#include "barc/log.hpp"
#include "barc/scoringSettings.hpp"
#include "barc/util.hpp"
#include "pros/error.h"
#include "pros/rtos.hpp"
#include <algorithm>
#include <cmath>

using namespace barc;
using namespace barc::ScoringSettings;

ScoringMech::ScoringMech(pros::Motor &cascadeMotor, pros::Motor &twoBarMotor, pros::Motor &clawMotor,
                         pros::Rotation &cascadeRotation, pros::Rotation &twoBarRotation, pros::Rotation &clawRotation,
                         Piston &clawPiston, Intake &intake)
    : cascadeMotor(cascadeMotor), twoBarMotor(twoBarMotor), clawMotor(clawMotor), cascadeRotation(cascadeRotation),
      twoBarRotation(twoBarRotation), clawRotation(clawRotation), clawPiston(clawPiston), intake(intake) {}

void ScoringMech::initialize() {
  cascadeMotor.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
  twoBarMotor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  clawMotor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

  intake.initialize();
  stopAll();

  cascadeRotation.reset_position();
  twoBarRotation.reset_position();
  clawRotation.reset_position();

  currentState = ScoringState::LOAD;
  loadToLowRequested = false;
  startPhase(ScoringPhase::IDLE);
  openClaw();
}

void ScoringMech::update() {
  if (manualTwoBarCommand != ManualTwoBarCommand::STOP) {
    if (currentPhase != ScoringPhase::IDLE) {
      cancel();
    }
    updateManualTwoBar();
    updateClawAdjustment(true);
    updateCascadeControl();
    return;
  }

  if (currentPhase != ScoringPhase::IDLE) {
    updateStateMachine();
    updateCascadeControl();
    return;
  }

  if (!autonTwoBarOverride) {
    moveTwoBar(0);
  }
  updateClawAdjustment(false);
  updateCascadeControl();
}

// X is pressed
void ScoringMech::nextState() {
  const bool recoveringFromFault = currentPhase == ScoringPhase::FAULT;
  if (recoveringFromFault) {
    clearFaultToManual();
  } else if (currentPhase != ScoringPhase::IDLE) {
    return;
  }

  stopClawAdjustment();
  if (currentState == ScoringState::MANUAL) {
    const int highBoundary =
        recoveringFromFault ? HIGH_TWO_BAR_POSITION : HIGH_TWO_BAR_POSITION + MANUAL_STATE_POSITION_THRESHOLD;
    startNextStateFromPosition(highBoundary);
  } else if (currentState == ScoringState::LOAD) {
    loadToLowRequested = false;
    closeClaw();
    startPhase(ScoringPhase::LOAD_TO_HIGH_PREPARE);
  } else if (currentState == ScoringState::HIGH_POSITION) {
    startPhase(ScoringPhase::HIGH_TO_LOW_MOVE);
  }
}

// B is pressed
void ScoringMech::previousState() {
  const bool recoveringFromFault = currentPhase == ScoringPhase::FAULT;
  if (recoveringFromFault) {
    clearFaultToManual();
  } else if (currentPhase != ScoringPhase::IDLE) {
    return;
  }

  stopClawAdjustment();
  if (currentState == ScoringState::MANUAL) {
    // Treat a small overshoot past HIGH as HIGH, so one B press returns to LOAD.
    const int highBoundary = HIGH_TWO_BAR_POSITION - MANUAL_STATE_POSITION_THRESHOLD;
    startPreviousStateFromPosition(highBoundary);
  } else if (currentState == ScoringState::LOW_POSITION) {
    closeClaw();
    startPhase(ScoringPhase::LOW_TO_HIGH_MOVE);
  } else if (currentState == ScoringState::HIGH_POSITION) {
    openClaw();
    startPhase(ScoringPhase::HIGH_TO_LOAD_PREPARE);
  }
}

void ScoringMech::moveLoadToLow(int clawPosition, int cascadePosition) {
  if (currentPhase != ScoringPhase::IDLE || currentState != ScoringState::LOAD) {
    return;
  }

  loadToLowRequested = true;
  loadToLowClawPosition = clawPosition;
  stopClawAdjustment();
  closeClaw();
  startPhase(ScoringPhase::LOAD_TO_HIGH_PREPARE);
  moveCascadeToPosition(cascadePosition);
}

void ScoringMech::moveLoadToLowSafe(int clawPosition, int cascadePosition) {
  if (currentPhase != ScoringPhase::IDLE || currentState != ScoringState::LOAD) {
    return;
  }

  loadToLowClawPosition = clawPosition;
  loadToLowFinalCascadePosition = cascadePosition;
  cascadeControlActive = false;
  stopClawAdjustment();
  closeClaw();
  startPhase(ScoringPhase::LOAD_TO_LOW_SAFE_MOVE);
}

void ScoringMech::moveLowToLoad() {
  if (currentPhase != ScoringPhase::IDLE || currentState != ScoringState::LOW_POSITION) {
    return;
  }

  stopClawAdjustment();
  // The autonomous preload was just released; keep the piston open while
  // returning the mechanism to LOAD so it cannot grab the Pin again.
  openClaw();
  cascadeControlActive = false;
  startPhase(ScoringPhase::LOW_TO_LOAD_MOVE);
}

// Driver A: re-seat the claw at its LOW position so Alex can match load. Only
// runs while idle in the LOW state so it can't disturb any other operation.
void ScoringMech::fixClawMatchLoading() {
  if (currentPhase != ScoringPhase::IDLE || currentState != ScoringState::LOW_POSITION) {
    return;
  }

  stopClawAdjustment();
  startPhase(ScoringPhase::FIX_CLAW_MATCH_LOADING);
}

void ScoringMech::cancel() {
  loadToLowRequested = false;
  stopAll();
  startPhase(ScoringPhase::IDLE);
}

// The pneumatic is physically reversed on this robot.
void ScoringMech::openClaw() { clawPiston.setValue(Piston::CLOSED); }
void ScoringMech::closeClaw() { clawPiston.setValue(Piston::OPEN); }

void ScoringMech::toggleClawPiston() { clawPiston.toggle(); }

void ScoringMech::toggleClaw() {
  if (currentPhase == ScoringPhase::FAULT) {
    clearFaultToManual();
    stopClawAdjustment();
  }

  if (currentPhase == ScoringPhase::LOW_CLAW_CLOSE || currentPhase == ScoringPhase::LOW_CLAW_RETURN) {
    return;
  }

  if (currentPhase != ScoringPhase::IDLE) {
    return;
  }

  const int twoBarPosition = twoBarRotation.get_position();
  const int clawPosition = clawRotation.get_position();
  const bool clawIsOpen = !clawPiston.getValue();

  if (clawIsOpen && twoBarPosition != PROS_ERR && clawPosition != PROS_ERR &&
      twoBarPosition <= LOW_CLAW_CLOSE_TWO_BAR_POSITION) {
    startPhase(ScoringPhase::LOW_CLAW_CLOSE);
    return;
  }

  clawPiston.toggle();
}

void ScoringMech::manualTwoBarUp() { manualTwoBarCommand = ManualTwoBarCommand::UP; }
void ScoringMech::manualTwoBarDown() { manualTwoBarCommand = ManualTwoBarCommand::DOWN; }
void ScoringMech::stopManualTwoBar() { manualTwoBarCommand = ManualTwoBarCommand::STOP; }
// Manual cascade input overrides and cancels any background cascade move.
void ScoringMech::manualCascadeUp() {
  cascadeControlActive = false;
  moveCascade(MANUAL_CASCADE_SPEED);
}
void ScoringMech::manualCascadeDown() {
  cascadeControlActive = false;
  moveCascade(-MANUAL_CASCADE_SPEED);
}
void ScoringMech::stopManualCascade() { moveCascade(0); }

bool ScoringMech::isUsingIntake() const {
  return currentPhase == ScoringPhase::LOAD_TO_HIGH_PREPARE ||
         currentPhase == ScoringPhase::LOAD_TO_LOW_SAFE_MOVE;
}

bool ScoringMech::isUsingCascade() const {
  return currentPhase == ScoringPhase::LOAD_TO_HIGH_PREPARE || currentPhase == ScoringPhase::LOW_TO_LOAD_MOVE ||
         currentPhase == ScoringPhase::HIGH_TO_LOAD_PREPARE ||
         currentPhase == ScoringPhase::LOAD_TO_LOW_SAFE_MOVE;
}

int ScoringMech::getTwoBarPosition() const { return twoBarRotation.get_position(); }
int ScoringMech::getClawPosition() const { return clawRotation.get_position(); }
int ScoringMech::getCascadePosition() const { return cascadeRotation.get_position(); }
int ScoringMech::getTwoBarCommand() const { return twoBarCommand; }

const char *ScoringMech::getStateName() const {
  switch (currentState) {
  case ScoringState::MANUAL:
    return "MANUAL";
  case ScoringState::HIGH_POSITION:
    return "HIGH";
  case ScoringState::LOW_POSITION:
    return "LOW";
  default:
    return "LOAD";
  }
}

const char *ScoringMech::getPhaseName() const {
  switch (currentPhase) {
  case ScoringPhase::LOAD_TO_HIGH_PREPARE:
    return "LOAD-HIGH PREP";
  case ScoringPhase::LOAD_TO_HIGH_MOVE:
    return "LOAD-HIGH MOVE";
  case ScoringPhase::LOAD_TO_LOW_MOVE:
    return "LOAD-LOW MOVE";
  case ScoringPhase::LOAD_TO_LOW_SAFE_MOVE:
    return "LOAD-LOW SAFE MOVE";
  case ScoringPhase::LOW_TO_LOAD_MOVE:
    return "LOW-LOAD MOVE";
  case ScoringPhase::HIGH_TO_LOW_MOVE:
    return "HIGH-LOW MOVE";
  case ScoringPhase::LOW_TO_HIGH_MOVE:
    return "LOW-HIGH MOVE";
  case ScoringPhase::HIGH_TO_LOAD_PREPARE:
    return "HIGH-LOAD PREP";
  case ScoringPhase::HIGH_TO_LOAD_MOVE:
    return "HIGH-LOAD MOVE";
  case ScoringPhase::LOW_CLAW_CLOSE:
    return "LOW CLAW CLOSE";
  case ScoringPhase::LOW_CLAW_RETURN:
    return "LOW CLAW RETURN";
  case ScoringPhase::FIX_CLAW_MATCH_LOADING:
    return "FIX CLAW LOAD";
  case ScoringPhase::FAULT:
    switch (faultReason) {
    case FaultReason::SENSOR:
      return "FAULT SENSOR";
    case FaultReason::MOVEMENT_TIMEOUT:
      return "FAULT MOVE TIME";
    case FaultReason::CASCADE_TIMEOUT:
      return "FAULT CASCADE";
    case FaultReason::CLAW_TIMEOUT:
      return "FAULT CLAW";
    default:
      return "FAULT";
    }
  default:
    return "IDLE";
  }
}

void ScoringMech::moveCascade(int velocity) { cascadeMotor.move_velocity(velocity); }

void ScoringMech::moveTwoBar(int velocity) {
  twoBarCommand = velocity;
  twoBarMotor.move_velocity(velocity);
}

void ScoringMech::moveClaw(int velocity) { clawMotor.move_velocity(velocity); }

// Stops all scoring motors when an operation ends, is cancelled, or faults.
void ScoringMech::stopAll() {
  moveCascade(0);
  moveTwoBar(0);
  moveClaw(0);
  intake.stop();
}

void ScoringMech::startPhase(ScoringPhase phase) {
  const bool intakeWasInUse = isUsingIntake();
  const bool cascadeWasInUse = isUsingCascade();

  currentPhase = phase;
  if (phase != ScoringPhase::FAULT) {
    faultReason = FaultReason::NONE;
  }
  phaseStartTime = pros::millis();
  highClawSettleStartTime = 0;
  stableCycles = 0;
  twoBarReachedTarget = false;
  cascadeFinished = false;
  cascadeStoppedCycles = 0;
  lowToLoadClawReady = false;

  if (phase == ScoringPhase::LOW_TO_LOAD_MOVE || phase == ScoringPhase::HIGH_TO_LOAD_PREPARE) {
    cascadeStartPosition = cascadeRotation.get_position();
  }

  if (intakeWasInUse && !isUsingIntake()) {
    intake.stop();
  }
  if (cascadeWasInUse && !isUsingCascade()) {
    moveCascade(0);
  }
}

void ScoringMech::enterFault(FaultReason reason) {
  stopAll();
  faultReason = reason;
  startPhase(ScoringPhase::FAULT);
}

bool ScoringMech::phaseHasTimedOut(std::uint32_t timeout) const { return pros::millis() - phaseStartTime >= timeout; }

void ScoringMech::clearFaultToManual() {
  // Preserve the current position and return control to the driver.
  cancel();
  currentState = ScoringState::MANUAL;
}

void ScoringMech::startNextStateFromPosition(int highBoundary) {
  const int twoBarPosition = twoBarRotation.get_position();
  if (twoBarPosition == PROS_ERR) {
    enterFault(FaultReason::SENSOR);
    return;
  }

  if (twoBarPosition > highBoundary) {
    closeClaw();

    const int loadSafetyBoundary = LOAD_TWO_BAR_POSITION - MANUAL_STATE_POSITION_THRESHOLD;
    if (twoBarPosition > loadSafetyBoundary) {
      // Leaving the LOAD area requires the normal cascade/intake preparation.
      loadToLowRequested = false;
      startPhase(ScoringPhase::LOAD_TO_HIGH_PREPARE);
    } else {
      // Outside the LOAD area, leave the cascade where the driver put it.
      startPhase(ScoringPhase::LOAD_TO_HIGH_MOVE);
    }
    return;
  }

  // At HIGH or farther back, X settles the mechanism into LOW without
  // changing the cascade position.
  startPhase(ScoringPhase::HIGH_TO_LOW_MOVE);
}

void ScoringMech::startPreviousStateFromPosition(int highBoundary) {
  const int twoBarPosition = twoBarRotation.get_position();
  if (twoBarPosition == PROS_ERR) {
    enterFault(FaultReason::SENSOR);
    return;
  }

  if (twoBarPosition < highBoundary) {
    closeClaw();
    // Returning toward HIGH does not change the driver's cascade position.
    startPhase(ScoringPhase::LOW_TO_HIGH_MOVE);
    return;
  }

  // Every move into LOAD first lowers the cascade and prepares the claw.
  openClaw();
  startPhase(ScoringPhase::HIGH_TO_LOAD_PREPARE);
}

void ScoringMech::updateStateMachine() {
  switch (currentPhase) {
  case ScoringPhase::LOAD_TO_HIGH_PREPARE:
    updateLoadToHighPrepare();
    break;
  case ScoringPhase::LOAD_TO_HIGH_MOVE:
    updateLoadToHighMove();
    break;
  case ScoringPhase::LOAD_TO_LOW_MOVE:
    updateLoadToLowMove();
    break;
  case ScoringPhase::LOAD_TO_LOW_SAFE_MOVE:
    updateLoadToLowSafeMove();
    break;
  case ScoringPhase::LOW_TO_LOAD_MOVE:
    updateLowToLoadMove();
    break;
  case ScoringPhase::HIGH_TO_LOW_MOVE:
    updateHighToLowMove();
    break;
  case ScoringPhase::LOW_TO_HIGH_MOVE:
    updateLowToHighMove();
    break;
  case ScoringPhase::HIGH_TO_LOAD_PREPARE:
    updateHighToLoadPrepare();
    break;
  case ScoringPhase::HIGH_TO_LOAD_MOVE:
    updateHighToLoadMove();
    break;
  case ScoringPhase::LOW_CLAW_CLOSE:
    updateLowClawClose();
    break;
  case ScoringPhase::LOW_CLAW_RETURN:
    updateLowClawReturn();
    break;
  case ScoringPhase::FIX_CLAW_MATCH_LOADING:
    updateFixClawMatchLoading();
    break;
  case ScoringPhase::FAULT:
    stopAll();
    break;

  default:
    break;
  }
}

void ScoringMech::updateLoadToHighPrepare() {
  const int cascadePosition = cascadeRotation.get_position();
  const int twoBarPosition = twoBarRotation.get_position();
  if (cascadePosition == PROS_ERR || twoBarPosition == PROS_ERR || clawRotation.get_position() == PROS_ERR) {
    enterFault(FaultReason::SENSOR);
    return;
  }

  if (pros::millis() - phaseStartTime < LOAD_TO_HIGH_INTAKE_TIME) {
    intake.forward(100);
  } else {
    intake.stop();
  }
  if (loadToLowRequested) {
    // Autonomous LOAD -> LOW keeps moving while the cascade and claw prepare.
    moveTwoBar(twoBarPosition > LOW_TWO_BAR_POSITION ? LOAD_TO_HIGH_PREPARE_TWO_BAR_SPEED : 0);
  } else {
    // Normal LOAD -> HIGH moves only 7 degrees during preparation.
    moveTwoBar(twoBarPosition > LOAD_TO_HIGH_PREPARE_TWO_BAR_POSITION ? LOAD_TO_HIGH_PREPARE_TWO_BAR_SPEED : 0);
  }
  const bool clawReady = moveClawTo(LOAD_TO_HIGH_PREPARE_CLAW_POSITION, LOAD_TO_HIGH_PREPARE_CLAW_MAX_SPEED,
                                    HIGH_TO_LOAD_PREPARE_CLAW_TOLERANCE, LOAD_TO_HIGH_PREPARE_CLAW_MIN_SPEED);
  bool cascadeReady = false;
  if (loadToLowRequested) {
    // Autonomous LOAD -> LOW uses its requested cascade height instead of
    // waiting for the full LOAD -> HIGH cascade movement.
    cascadeReady = std::abs(cascadeTargetPosition - cascadePosition) <= HIGH_TO_LOAD_CASCADE_TOLERANCE;
    if (cascadeReady) {
      moveCascade(0);
    } else {
      simpleCascade(cascadeTargetPosition);
    }
  } else {
    const bool cascadeAlreadyRaised = std::abs(cascadePosition) >= LOAD_TO_HIGH_CASCADE_RAISED_POSITION;
    cascadeReady = cascadeAlreadyRaised || pros::millis() - phaseStartTime >= LOAD_TO_HIGH_CASCADE_TIME;
    moveCascade(cascadeReady ? 0 : LOAD_TO_HIGH_CASCADE_SPEED);
  }

  if (cascadeReady && phaseIsStable(true, clawReady)) {
    if (loadToLowRequested) {
      loadToLowRequested = false;
      startPhase(ScoringPhase::LOAD_TO_LOW_MOVE);
    } else {
      startPhase(ScoringPhase::LOAD_TO_HIGH_MOVE);
    }
  } else if (phaseHasTimedOut(LOAD_TO_HIGH_PREPARE_TIMEOUT)) {
    enterFault(!clawReady ? FaultReason::CLAW_TIMEOUT : FaultReason::MOVEMENT_TIMEOUT);
  }
}

void ScoringMech::updateLoadToHighMove() {
  const int twoBarPosition = twoBarRotation.get_position();
  if (twoBarPosition == PROS_ERR || clawRotation.get_position() == PROS_ERR) {
    enterFault(FaultReason::SENSOR);
    return;
  }

  const int signedTwoBarError = HIGH_TWO_BAR_POSITION - twoBarPosition;
  bool twoBarReady = false;
  if (signedTwoBarError < -HIGH_TWO_BAR_FAST_ERROR) {
    moveTwoBar(LOAD_TO_HIGH_TWO_BAR_FULL_SPEED);
  } else {
    twoBarReady = moveTwoBarTo(HIGH_TWO_BAR_POSITION, highTwoBarSpeed(std::abs(signedTwoBarError)), TWO_BAR_TOLERANCE);
  }

  const float progress =
      std::clamp(static_cast<float>(-twoBarPosition) / static_cast<float>(-HIGH_TWO_BAR_POSITION), 0.0f, 1.0f);
  const int movingClawTarget =
      twoBarReady ? HIGH_CLAW_POSITION
                  : static_cast<int>(LOAD_TO_HIGH_PREPARE_CLAW_POSITION +
                                     progress * (HIGH_CLAW_POSITION - LOAD_TO_HIGH_PREPARE_CLAW_POSITION));
  const bool clawReady =
      moveClawTo(movingClawTarget, LOAD_TO_HIGH_CLAW_MAX_SPEED, CLAW_TOLERANCE, LOAD_TO_HIGH_CLAW_MIN_SPEED);

  if (twoBarReady && !clawReady) {
    if (highClawSettleStartTime == 0) {
      highClawSettleStartTime = pros::millis();
    } else if (pros::millis() - highClawSettleStartTime >= LOAD_TO_HIGH_CLAW_SETTLE_TIMEOUT) {
      enterFault(FaultReason::CLAW_TIMEOUT);
      return;
    }
  } else if (!twoBarReady) {
    highClawSettleStartTime = 0;
  }

  if (phaseIsStable(twoBarReady, clawReady)) {
    currentState = ScoringState::HIGH_POSITION;
    startPhase(ScoringPhase::IDLE);
  } else if (phaseHasTimedOut(SCORING_MOVE_TIMEOUT)) {
    enterFault(FaultReason::MOVEMENT_TIMEOUT);
  }
}

void ScoringMech::updateLoadToLowMove() {
  const int twoBarPosition = twoBarRotation.get_position();
  const int clawPosition = clawRotation.get_position();
  if (twoBarPosition == PROS_ERR || clawPosition == PROS_ERR) {
    enterFault(FaultReason::SENSOR);
    return;
  }

  const int twoBarError = std::abs(LOW_TWO_BAR_POSITION - twoBarPosition);
  const int twoBarSpeed =
      twoBarError > LOW_TWO_BAR_PRECISE_ERROR ? LOW_TWO_BAR_FAST_SPEED : LOAD_TO_LOW_TWO_BAR_PRECISE_SPEED;

  // Move continuously over HIGH and stop only after reaching LOW.
  if (twoBarPosition <= LOW_TWO_BAR_POSITION) {
    twoBarReachedTarget = true;
  } else if (!twoBarReachedTarget) {
    twoBarReachedTarget = moveTwoBarTo(LOW_TWO_BAR_POSITION, twoBarSpeed, LOAD_TO_LOW_TWO_BAR_TOLERANCE,
                                       LOAD_TO_LOW_TWO_BAR_PRECISE_SPEED);
  }
  if (twoBarReachedTarget) {
    moveTwoBar(0);
  }

  const bool clawReady =
      moveClawTo(loadToLowClawPosition, LOAD_TO_LOW_CLAW_MAX_SPEED, CLAW_TOLERANCE, LOAD_TO_HIGH_CLAW_MIN_SPEED);

  if (phaseIsStable(twoBarReachedTarget, clawReady)) {
    currentState = ScoringState::LOW_POSITION;
    startPhase(ScoringPhase::IDLE);
  } else if (phaseHasTimedOut(LOAD_TO_LOW_TIMEOUT)) {
    logMessage(INFO, "[scoring] LOAD->LOW timeout: 2BAR %d/%d, CLAW %d/%d\n", twoBarPosition, LOW_TWO_BAR_POSITION,
               clawPosition, loadToLowClawPosition);
    enterFault(FaultReason::MOVEMENT_TIMEOUT);
  }
}

void ScoringMech::updateLoadToLowSafeMove() {
  const int twoBarPosition = twoBarRotation.get_position();
  const int clawPosition = clawRotation.get_position();
  const int cascadePosition = cascadeRotation.get_position();
  if (twoBarPosition == PROS_ERR || clawPosition == PROS_ERR || cascadePosition == PROS_ERR) {
    enterFault(FaultReason::SENSOR);
    return;
  }

  if (pros::millis() - phaseStartTime < LOAD_TO_HIGH_INTAKE_TIME) {
    intake.forward(100);
  } else {
    intake.stop();
  }

  const int twoBarError = std::abs(LOW_TWO_BAR_POSITION - twoBarPosition);
  int twoBarSpeed =
      twoBarError > LOW_TWO_BAR_PRECISE_ERROR ? LOAD_TO_LOW_SAFE_TWO_BAR_FAST_SPEED
                                              : LOAD_TO_LOW_TWO_BAR_PRECISE_SPEED;

  // Use the proven slow LOAD clearance motion, then continue without pausing.
  if (twoBarPosition > LOAD_TO_HIGH_PREPARE_TWO_BAR_POSITION) {
    twoBarSpeed = LOAD_TO_HIGH_PREPARE_TWO_BAR_SPEED;
  }

  if (twoBarPosition <= LOW_TWO_BAR_POSITION) {
    twoBarReachedTarget = true;
  } else if (!twoBarReachedTarget) {
    twoBarReachedTarget = moveTwoBarTo(LOW_TWO_BAR_POSITION, twoBarSpeed, LOAD_TO_LOW_TWO_BAR_TOLERANCE,
                                       LOAD_TO_LOW_TWO_BAR_PRECISE_SPEED);
  }
  if (twoBarReachedTarget) {
    moveTwoBar(0);
  }

  // Do not pull directly from the LOAD preparation angle to the LOW angle.
  // Follow the two-bar so the cup stays supported throughout the movement.
  const float clawProgress =
      std::clamp(static_cast<float>(LOAD_TO_HIGH_PREPARE_TWO_BAR_POSITION - twoBarPosition) /
                     static_cast<float>(LOAD_TO_HIGH_PREPARE_TWO_BAR_POSITION - LOW_TWO_BAR_POSITION),
                 0.0f, 1.0f);
  const int movingClawTarget =
      static_cast<int>(std::lround(LOAD_TO_HIGH_PREPARE_CLAW_POSITION +
                                   clawProgress * (loadToLowClawPosition - LOAD_TO_HIGH_PREPARE_CLAW_POSITION)));
  const bool clawReady =
      moveClawTo(movingClawTarget, HIGH_TO_LOW_CLAW_MAX_SPEED, CLAW_TOLERANCE, CLAW_MIN_SPEED);

  // Raise for cup clearance while the arm crosses the LOAD-to-HIGH region.
  // Once past HIGH, move toward the requested cascade position concurrently.
  const int clearanceCascadePosition =
      std::max(loadToLowFinalCascadePosition, LOAD_TO_LOW_SAFE_CASCADE_CLEARANCE_POSITION);
  const int movingCascadeTarget =
      twoBarPosition > HIGH_TWO_BAR_POSITION ? clearanceCascadePosition : loadToLowFinalCascadePosition;
  simpleCascade(movingCascadeTarget);
  const bool cascadeReady =
      std::abs(loadToLowFinalCascadePosition - cascadePosition) <= HIGH_TO_LOAD_CASCADE_TOLERANCE;

  if (phaseIsStable(twoBarReachedTarget && clawReady, cascadeReady)) {
    currentState = ScoringState::LOW_POSITION;
    startPhase(ScoringPhase::IDLE);
  } else if (phaseHasTimedOut(LOAD_TO_LOW_TIMEOUT)) {
    logMessage(INFO, "[scoring] SAFE LOAD->LOW timeout: 2BAR %d/%d, CLAW %d/%d (moving %d), CASCADE %d/%d\n",
               twoBarPosition, LOW_TWO_BAR_POSITION, clawPosition, loadToLowClawPosition, movingClawTarget,
               cascadePosition, loadToLowFinalCascadePosition);
    enterFault(!clawReady ? FaultReason::CLAW_TIMEOUT : FaultReason::MOVEMENT_TIMEOUT);
  }
}

void ScoringMech::updateLowToLoadMove() {
  const int twoBarPosition = twoBarRotation.get_position();
  const int clawPosition = clawRotation.get_position();
  if (twoBarPosition == PROS_ERR || clawPosition == PROS_ERR || cascadeRotation.get_position() == PROS_ERR) {
    enterFault(FaultReason::SENSOR);
    return;
  }

  // Lower the cascade while the two-bar returns toward LOAD.
  if (!cascadeFinished) {
    cascadeFinished = lowerCascadeTo(HIGH_TO_LOAD_CASCADE_POSITION, HIGH_TO_LOAD_CASCADE_MAX_SPEED,
                                     HIGH_TO_LOAD_CASCADE_TOLERANCE, HIGH_TO_LOAD_CASCADE_MIN_SPEED);
  } else {
    moveCascade(0);
  }

  // Give the two-bar 100 ms to lift the claw clear of the intake, then rotate
  // the claw directly into its LOAD position.
  if (pros::millis() - phaseStartTime < LOW_TO_LOAD_CLAW_DELAY) {
    moveClaw(0);
  } else if (!lowToLoadClawReady && clawPosition >= LOAD_CLAW_POSITION - LOW_TO_LOAD_CLAW_TOLERANCE) {
    // This movement is one-way. Stop after reaching the target instead of
    // reversing and oscillating around it.
    moveClaw(0);
    lowToLoadClawReady = true;
  } else if (!lowToLoadClawReady) {
    lowToLoadClawReady =
        moveClawTo(LOAD_CLAW_POSITION, LOAD_TO_LOW_CLAW_MAX_SPEED, LOW_TO_LOAD_CLAW_TOLERANCE, CLAW_MIN_SPEED);
  } else {
    moveClaw(0);
  }

  const int twoBarSpeed = twoBarPosition < LOW_TO_LOAD_SLOW_POSITION ? LOW_TWO_BAR_FAST_SPEED : LOW_TO_LOAD_SLOW_SPEED;

  // Move continuously, slowing only after passing HIGH on the way to LOAD.
  if (twoBarPosition >= LOAD_TWO_BAR_POSITION) {
    twoBarReachedTarget = true;
  } else if (!lowToLoadClawReady && twoBarPosition >= LOW_TO_LOAD_WAIT_POSITION) {
    // Wait just before HIGH only when the claw has not reached 0 yet.
    moveTwoBar(0);
  } else if (!twoBarReachedTarget) {
    twoBarReachedTarget =
        moveTwoBarTo(LOAD_TWO_BAR_POSITION, twoBarSpeed, LOAD_TO_LOW_TWO_BAR_TOLERANCE, LOW_TO_LOAD_SLOW_SPEED);
  }
  if (twoBarReachedTarget) {
    moveTwoBar(0);
  }

  if (phaseIsStable(twoBarReachedTarget, cascadeFinished && lowToLoadClawReady)) {
    currentState = ScoringState::LOAD;
    openClaw();
    startPhase(ScoringPhase::IDLE);
  } else if (phaseHasTimedOut(LOW_TO_LOAD_TIMEOUT)) {
    logMessage(INFO, "[scoring] LOW->LOAD timeout: 2BAR %d/%d, CLAW %d/%d\n", twoBarPosition, LOAD_TWO_BAR_POSITION,
               clawPosition, LOAD_CLAW_POSITION);
    enterFault(FaultReason::MOVEMENT_TIMEOUT);
  }
}

void ScoringMech::updateHighToLowMove() {
  const int twoBarPosition = twoBarRotation.get_position();
  if (twoBarPosition == PROS_ERR || clawRotation.get_position() == PROS_ERR) {
    enterFault(FaultReason::SENSOR);
    return;
  }

  const int error = std::abs(LOW_TWO_BAR_POSITION - twoBarPosition);
  const int maximumSpeed = error > LOW_TWO_BAR_PRECISE_ERROR ? LOW_TWO_BAR_FAST_SPEED : LOW_TWO_BAR_PRECISE_SPEED;

  // Stop after reaching LOW; do not reverse the two-bar after an overshoot.
  if (twoBarPosition <= LOW_TWO_BAR_POSITION) {
    twoBarReachedTarget = true;
  } else if (!twoBarReachedTarget) {
    twoBarReachedTarget =
        moveTwoBarTo(LOW_TWO_BAR_POSITION, maximumSpeed, TWO_BAR_TOLERANCE, LOW_TWO_BAR_PRECISE_SPEED);
  }
  if (twoBarReachedTarget) {
    moveTwoBar(0);
  }

  const bool clawReady = moveClawTo(LOW_CLAW_POSITION, HIGH_TO_LOW_CLAW_MAX_SPEED, CLAW_TOLERANCE, CLAW_MIN_SPEED);

  if (phaseIsStable(twoBarReachedTarget, clawReady)) {
    currentState = ScoringState::LOW_POSITION;
    startPhase(ScoringPhase::IDLE);
  } else if (phaseHasTimedOut(SCORING_MOVE_TIMEOUT)) {
    enterFault(FaultReason::MOVEMENT_TIMEOUT);
  }
}

void ScoringMech::updateLowToHighMove() {
  const int twoBarPosition = twoBarRotation.get_position();
  if (twoBarPosition == PROS_ERR || clawRotation.get_position() == PROS_ERR) {
    enterFault(FaultReason::SENSOR);
    return;
  }

  // Stop after reaching HIGH; do not reverse the two-bar after an overshoot.
  if (twoBarPosition >= HIGH_TWO_BAR_POSITION - TWO_BAR_TOLERANCE) {
    twoBarReachedTarget = true;
  } else if (!twoBarReachedTarget) {
    twoBarReachedTarget = moveTwoBarTo(
        HIGH_TWO_BAR_POSITION, highTwoBarSpeed(std::abs(HIGH_TWO_BAR_POSITION - twoBarPosition)), TWO_BAR_TOLERANCE);
  }
  if (twoBarReachedTarget) {
    moveTwoBar(0);
  }

  const bool clawReady = moveClawTo(HIGH_CLAW_POSITION, LOW_TO_HIGH_CLAW_MAX_SPEED, CLAW_TOLERANCE, CLAW_MIN_SPEED);

  if (phaseIsStable(twoBarReachedTarget, clawReady)) {
    currentState = ScoringState::HIGH_POSITION;
    startPhase(ScoringPhase::IDLE);
  } else if (phaseHasTimedOut(SCORING_MOVE_TIMEOUT)) {
    enterFault(FaultReason::MOVEMENT_TIMEOUT);
  }
}

void ScoringMech::updateHighToLoadPrepare() {
  const int clawPosition = clawRotation.get_position();
  if (cascadeRotation.get_position() == PROS_ERR || clawPosition == PROS_ERR) {
    enterFault(FaultReason::SENSOR);
    return;
  }

  moveTwoBar(0);
  // Stop after reaching the target; do not reverse the claw after an overshoot.
  const bool clawReady = clawPosition <= HIGH_TO_LOAD_CLAW_POSITION;
  if (clawReady) {
    moveClaw(0);
  } else {
    moveClawTo(HIGH_TO_LOAD_CLAW_POSITION, HIGH_TO_LOAD_PREPARE_CLAW_MAX_SPEED, 0, HIGH_TO_LOAD_PREPARE_CLAW_MIN_SPEED);
  }
  if (!cascadeFinished) {
    cascadeFinished = lowerCascadeTo(HIGH_TO_LOAD_CASCADE_POSITION, HIGH_TO_LOAD_CASCADE_MAX_SPEED,
                                     HIGH_TO_LOAD_CASCADE_TOLERANCE, HIGH_TO_LOAD_CASCADE_MIN_SPEED);
  } else {
    moveCascade(0);
  }

  if (phaseIsStable(cascadeFinished, clawReady)) {
    startPhase(ScoringPhase::HIGH_TO_LOAD_MOVE);
  } else if (phaseHasTimedOut(HIGH_TO_LOAD_CASCADE_TIMEOUT)) {
    enterFault(cascadeFinished ? FaultReason::CLAW_TIMEOUT : FaultReason::CASCADE_TIMEOUT);
  }
}

void ScoringMech::updateHighToLoadMove() {
  const int twoBarPosition = twoBarRotation.get_position();
  const int clawPosition = clawRotation.get_position();
  if (twoBarPosition == PROS_ERR || clawPosition == PROS_ERR) {
    enterFault(FaultReason::SENSOR);
    return;
  }

  const int error = std::abs(LOAD_TWO_BAR_POSITION - twoBarPosition);
  const int maximumSpeed =
      error > HIGH_TO_LOAD_TWO_BAR_PRECISE_ERROR ? HIGH_TO_LOAD_TWO_BAR_FAST_SPEED : HIGH_TO_LOAD_TWO_BAR_PRECISE_SPEED;
  // Stop after reaching LOAD; do not reverse the two-bar after an overshoot.
  if (twoBarPosition >= LOAD_TWO_BAR_POSITION - HIGH_TO_LOAD_TWO_BAR_TOLERANCE) {
    twoBarReachedTarget = true;
  } else if (!twoBarReachedTarget) {
    twoBarReachedTarget = moveTwoBarTo(LOAD_TWO_BAR_POSITION, maximumSpeed, HIGH_TO_LOAD_TWO_BAR_TOLERANCE,
                                       HIGH_TO_LOAD_TWO_BAR_MIN_SPEED);
  }
  if (twoBarReachedTarget) {
    moveTwoBar(0);
  }

  // Keep the claw movement one-way during the entire transition.
  const bool clawReady = clawPosition <= HIGH_TO_LOAD_CLAW_POSITION + HIGH_TO_LOAD_CLAW_TOLERANCE;
  if (clawReady) {
    moveClaw(0);
  } else {
    moveClawTo(HIGH_TO_LOAD_CLAW_POSITION, HIGH_TO_LOAD_MOVE_CLAW_MAX_SPEED, HIGH_TO_LOAD_CLAW_TOLERANCE,
               CLAW_MIN_SPEED);
  }

  if (phaseIsStable(twoBarReachedTarget, clawReady)) {
    currentState = ScoringState::LOAD;
    openClaw();
    startPhase(ScoringPhase::IDLE);
  } else if (phaseHasTimedOut(SCORING_MOVE_TIMEOUT)) {
    enterFault(FaultReason::MOVEMENT_TIMEOUT);
  }
}

void ScoringMech::updateLowClawClose() {
  const int clawPosition = clawRotation.get_position();
  if (clawPosition == PROS_ERR) {
    enterFault(FaultReason::SENSOR);
    return;
  }

  moveTwoBar(0);
  const int error = LOW_CLAW_CLOSE_POSITION - clawPosition;
  if (pros::millis() - phaseStartTime < LOW_CLAW_CLOSE_TIME && std::abs(error) > CLAW_TOLERANCE) {
    moveClaw(sgn(error) * LOW_CLAW_CLOSE_SPEED);
    stableCycles = 0;
    return;
  }

  const bool clawReady = moveClawTo(LOW_CLAW_CLOSE_POSITION, LOW_CLAW_MAX_SPEED, CLAW_TOLERANCE, CLAW_MIN_SPEED);
  if (phaseIsStable(true, clawReady)) {
    closeClaw();
    startPhase(ScoringPhase::LOW_CLAW_RETURN);
  } else if (phaseHasTimedOut(LOW_CLAW_TIMEOUT)) {
    enterFault(FaultReason::CLAW_TIMEOUT);
  }
}

void ScoringMech::updateLowClawReturn() {
  if (clawRotation.get_position() == PROS_ERR) {
    enterFault(FaultReason::SENSOR);
    return;
  }

  moveTwoBar(0);
  const bool clawReady = moveClawTo(LOW_CLAW_POSITION, LOW_CLAW_MAX_SPEED, CLAW_TOLERANCE, CLAW_MIN_SPEED);
  if (phaseIsStable(true, clawReady)) {
    startPhase(ScoringPhase::IDLE);
  } else if (phaseHasTimedOut(LOW_CLAW_TIMEOUT)) {
    enterFault(FaultReason::CLAW_TIMEOUT);
  }
}

// Moves ONLY the claw back to its LOW position (leaves the two-bar, cascade, and
// piston untouched), then returns to IDLE with the completed state still LOW.
// Mirrors updateLowClawReturn but never operates the piston, so it is safe to
// press repeatedly while match loading.
void ScoringMech::updateFixClawMatchLoading() {
  if (clawRotation.get_position() == PROS_ERR) {
    enterFault(FaultReason::SENSOR);
    return;
  }

  moveTwoBar(0);
  const bool clawReady = moveClawTo(LOW_CLAW_POSITION, LOW_CLAW_MAX_SPEED, CLAW_TOLERANCE, CLAW_MIN_SPEED);
  if (phaseIsStable(true, clawReady)) {
    startPhase(ScoringPhase::IDLE);
  } else if (phaseHasTimedOut(LOW_CLAW_TIMEOUT)) {
    enterFault(FaultReason::CLAW_TIMEOUT);
  }
}

bool ScoringMech::moveTwoBarTo(int targetPosition, int maximumSpeed, int tolerance, int minimumSpeed) {
  const int currentPosition = twoBarRotation.get_position();
  if (currentPosition == PROS_ERR) {
    moveTwoBar(0);
    return false;
  }

  const int error = targetPosition - currentPosition;
  if (std::abs(error) <= tolerance) {
    moveTwoBar(0);
    return true;
  }

  int speed = std::clamp(static_cast<int>(std::abs(error) * TWO_BAR_KP), 0, maximumSpeed);
  if (minimumSpeed > 0) {
    speed = std::max(speed, std::min(minimumSpeed, maximumSpeed));
  }
  // Positive motor speed decreases the two-bar sensor position.
  moveTwoBar(-sgn(error) * speed);
  return false;
}

bool ScoringMech::moveClawTo(int targetPosition, int maximumSpeed, int tolerance, int minimumSpeed) {
  const int currentPosition = clawRotation.get_position();
  if (currentPosition == PROS_ERR) {
    moveClaw(0);
    return false;
  }

  const int error = targetPosition - currentPosition;
  if (std::abs(error) <= tolerance) {
    moveClaw(0);
    return true;
  }

  int speed = std::clamp(static_cast<int>(std::abs(error) * CLAW_KP), 0, maximumSpeed);
  if (minimumSpeed > 0) {
    speed = std::max(speed, std::min(minimumSpeed, maximumSpeed));
  }
  moveClaw(sgn(error) * speed);
  return false;
}

bool ScoringMech::lowerCascadeTo(int targetPosition, int maximumSpeed, int tolerance, int minimumSpeed) {
  const int currentPosition = cascadeRotation.get_position();
  if (currentPosition == PROS_ERR) {
    moveCascade(0);
    return false;
  }

  // Lowering is a one-way winch movement. Stop once the sensor reaches or
  // passes the target; continuing past it would wrap the winch and raise the
  // cascade again.
  if (currentPosition <= targetPosition + tolerance) {
    moveCascade(0);
    return true;
  }

  const int error = targetPosition - currentPosition;

  const int distanceMoved = std::abs(currentPosition - cascadeStartPosition);
  const bool movedEnough = distanceMoved >= HIGH_TO_LOAD_CASCADE_MIN_TRAVEL;
  const double actualSpeed = std::abs(cascadeMotor.get_actual_velocity());

  // Once the cascade has travelled safely, no motor movement for 50 ms means
  // it reached the bottom or cannot move farther. Stop instead of ticking.
  if (movedEnough && actualSpeed <= CASCADE_STOPPED_SPEED) {
    cascadeStoppedCycles++;
  } else {
    cascadeStoppedCycles = 0;
  }
  if (cascadeStoppedCycles >= CASCADE_STOPPED_CYCLES) {
    moveCascade(0);
    return true;
  }

  int speed = std::clamp(static_cast<int>(std::abs(error) * CASCADE_KP), 0, maximumSpeed);
  speed = std::max(speed, std::min(minimumSpeed, maximumSpeed));
  moveCascade(-speed);
  return false;
}

bool ScoringMech::phaseIsStable(bool twoBarReady, bool clawReady) {
  stableCycles = twoBarReady && clawReady ? stableCycles + 1 : 0;
  return stableCycles >= REQUIRED_STABLE_CYCLES;
}

int ScoringMech::highTwoBarSpeed(int absoluteError) {
  if (absoluteError > HIGH_TWO_BAR_FAST_ERROR) {
    return HIGH_TWO_BAR_FAST_SPEED;
  }
  if (absoluteError > HIGH_TWO_BAR_PRECISE_ERROR) {
    return HIGH_TWO_BAR_MEDIUM_SPEED;
  }
  return HIGH_TWO_BAR_PRECISE_SPEED;
}

void ScoringMech::updateManualTwoBar() {
  currentState = ScoringState::MANUAL;

  if (manualTwoBarCommand == ManualTwoBarCommand::UP) {
    moveTwoBar(-MANUAL_TWO_BAR_FULL_SPEED);
    return;
  }

  const int position = twoBarRotation.get_position();
  if (position == PROS_ERR || position <= MANUAL_TWO_BAR_REAR_LIMIT_POSITION) {
    moveTwoBar(0);
  } else if (position <= MANUAL_TWO_BAR_REAR_VERY_SLOW_POSITION) {
    moveTwoBar(MANUAL_TWO_BAR_REAR_VERY_SLOW_SPEED);
  } else if (position <= MANUAL_TWO_BAR_REAR_SLOW_POSITION) {
    moveTwoBar(MANUAL_TWO_BAR_REAR_SLOW_SPEED);
  } else {
    moveTwoBar(MANUAL_TWO_BAR_FULL_SPEED);
  }
}

void ScoringMech::stopClawAdjustment() {
  clawAdjustment = ClawAdjustment::OFF;
  twoBarStoppedCycles = 0;
}

void ScoringMech::updateClawAdjustment(bool manualInputActive) {
  // While autonScore() is driving the claw directly, do not command it here.
  if (autonClawOverride) {
    return;
  }

  const int twoBarPosition = twoBarRotation.get_position();
  const int clawPosition = clawRotation.get_position();
  if (twoBarPosition == PROS_ERR || clawPosition == PROS_ERR) {
    twoBarWasMoving = manualInputActive;
    stopClawAdjustment();
    moveClaw(0);
    return;
  }

  if (manualInputActive) {
    twoBarWasMoving = true;
    stopClawAdjustment();
    moveClaw(0);
    return;
  }

  const bool justReleased = twoBarWasMoving;
  twoBarWasMoving = false;
  if (justReleased) {
    if (twoBarPosition <= CLAW_FOLLOW_REAR_POSITION) {
      clawAdjustment = ClawAdjustment::WAITING_FOR_TWO_BAR;
      lastTwoBarPosition = twoBarPosition;
      twoBarStoppedCycles = 0;
    } else {
      stopClawAdjustment();
    }
    moveClaw(0);
    return;
  }

  if (twoBarPosition > CLAW_FOLLOW_REAR_POSITION || clawAdjustment == ClawAdjustment::OFF) {
    stopClawAdjustment();
    moveClaw(0);
    return;
  }

  const int positionChange = std::abs(twoBarPosition - lastTwoBarPosition);
  lastTwoBarPosition = twoBarPosition;
  twoBarStoppedCycles = positionChange <= CLAW_FOLLOW_STABLE_POSITION_DELTA ? twoBarStoppedCycles + 1 : 0;
  const bool twoBarStopped = twoBarStoppedCycles >= CLAW_FOLLOW_STABLE_CYCLES;

  if (clawAdjustment == ClawAdjustment::WAITING_FOR_TWO_BAR) {
    if (!twoBarStopped) {
      moveClaw(0);
      return;
    }
    clawAdjustment = ClawAdjustment::MOVING_CLAW;
  }

  const int target = twoBarPosition + CLAW_FOLLOW_POSITION_OFFSET;
  if (moveClawTo(target, CLAW_FOLLOW_MAX_SPEED, CLAW_FOLLOW_TOLERANCE, CLAW_FOLLOW_MIN_SPEED) && twoBarStopped) {
    clawAdjustment = ClawAdjustment::OFF;
  }
}

void ScoringMech::moveCascadeToScore(GoalType type, ScoringState state, ScoreType scoreType, int pinNumber) {}

void ScoringMech::callibrate(pros::Controller &controller) {
  while (true) {
    if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_UP)) {
      logMessage(DEBUG, "Cascade: %d\n", cascadeRotation.get_position());
      logMessage(DEBUG, "Two Bar: %d\n", twoBarRotation.get_position());
      logMessage(DEBUG, "Claw: %d\n", clawRotation.get_position());
    }
    pros::delay(100);
  }
}

// Per-tick proportional move of the cascade to an arbitrary position (either
// direction). Uses the same gain/speeds as the HIGH->LOAD cascade move;
// positive output raises, so sgn(error)*speed drives the correct way. Holds at
// 0 once inside tolerance. Call every cycle.
void ScoringMech::simpleCascade(int targetPosition) {
  const int currentPosition = cascadeRotation.get_position();
  if (currentPosition == PROS_ERR) {
    moveCascade(0);
    return;
  }

  const int error = targetPosition - currentPosition;
  if (std::abs(error) <= HIGH_TO_LOAD_CASCADE_TOLERANCE) {
    moveCascade(0);
    return;
  }

  int speed = std::clamp(static_cast<int>(std::abs(error) * CASCADE_KP), 0, HIGH_TO_LOAD_CASCADE_MAX_SPEED);
  speed = std::max(speed, std::min(HIGH_TO_LOAD_CASCADE_MIN_SPEED, HIGH_TO_LOAD_CASCADE_MAX_SPEED));
  moveCascade(sgn(error) * speed);
}

void ScoringMech::moveTwoBarAndClawToPosition(int twoBarPosition, int clawPosition) {
  autonTwoBarOverride = true;
  autonClawOverride = true;
  stopClawAdjustment();
  const std::uint32_t startTime = pros::millis();
  bool twoBarReady = false;
  bool clawReady = false;

  while (pros::millis() - startTime < SCORING_MOVE_TIMEOUT) {
    twoBarReady = moveTwoBarTo(twoBarPosition, 100, TWO_BAR_TOLERANCE, HIGH_TWO_BAR_PRECISE_SPEED);
    clawReady = moveClawTo(clawPosition, 100, CLAW_TOLERANCE, CLAW_MIN_SPEED);
    if (twoBarReady && clawReady) {
      break;
    }
    pros::delay(10);
  }

  moveTwoBar(0);
  moveClaw(0);
  autonTwoBarOverride = false;
  autonClawOverride = false;
  currentState = ScoringState::MANUAL;

  if (!twoBarReady || !clawReady) {
    logMessage(INFO, "[scoring] 2BAR/CLAW move timeout: 2BAR %d/%d, CLAW %d/%d\n", twoBarRotation.get_position(),
               twoBarPosition, clawRotation.get_position(), clawPosition);
  }
}

void ScoringMech::moveClawToPosition(int targetPosition) {
  autonClawOverride = true;
  const std::uint32_t startTime = pros::millis();

  while (!moveClawTo(targetPosition, LOW_CLAW_MAX_SPEED, CLAW_TOLERANCE, CLAW_MIN_SPEED) &&
         pros::millis() - startTime < LOW_CLAW_TIMEOUT) {
    pros::delay(10);
  }

  moveClaw(0);
  autonClawOverride = false;
}

// Requests a background cascade move to targetPosition. This is a background
// controller, not a phase: it runs concurrently with any state transition that
// does not itself drive the cascade (e.g. HIGH -> LOW), and yields to the ones
// that do (the LOAD<->HIGH prepares).
void ScoringMech::moveCascadeToPosition(int targetPosition) {
  cascadeTargetPosition = targetPosition;
  cascadeControlActive = true;
}

// Runs every update() tick. Drives the cascade toward its background target
// unless a phase currently owns the cascade (LOAD->HIGH / HIGH->LOAD prepares),
// in which case it yields. Deactivates once within tolerance.
void ScoringMech::updateCascadeControl() {
  if (!cascadeControlActive || isUsingCascade()) {
    return;
  }

  const int cascadePosition = cascadeRotation.get_position();
  if (cascadePosition != PROS_ERR &&
      std::abs(cascadeTargetPosition - cascadePosition) <= HIGH_TO_LOAD_CASCADE_TOLERANCE) {
    moveCascade(0);
    cascadeControlActive = false;
    return;
  }

  simpleCascade(cascadeTargetPosition);
}

void ScoringMech::startAutonControlTask() {
  if (autonControlTask == nullptr) {
    autonControlTask = new pros::Task([this]() {
      while (true) {
        update();
        pros::delay(10);
      }
    });
  }
}

void ScoringMech::autonScore() {
  // Take the claw away from update()'s control task for the duration.
  autonClawOverride = true;

  bool clawReady = false;
  while (!clawReady) {
    clawReady = moveClawTo(LOW_CLAW_AUTON_DROP_POSITION, LOW_CLAW_MAX_SPEED, CLAW_TOLERANCE, CLAW_MIN_SPEED);
    pros::delay(200);
  }

  pros::delay(200);
  openClaw();
  pros::delay(300);

  clawReady = false;
  while (!clawReady) {
    clawReady = moveClawTo(LOW_CLAW_POSITION, LOW_CLAW_MAX_SPEED, CLAW_TOLERANCE, CLAW_MIN_SPEED);
    pros::delay(10);
  }

  autonClawOverride = false;
}
