#include "barc/scoringMech.hpp"
#include "barc/log.hpp"
#include "barc/util.hpp"
#include "pros/error.h"
#include "pros/rtos.hpp"
#include <algorithm>
#include <cmath>

using namespace barc;

// Scoring mechanism

ScoringMech::ScoringMech(pros::Motor &cascadeMotor, pros::Motor &twoBarMotor, pros::Motor &intakeMotor,
                         pros::Motor &clawMotor, pros::Rotation &cascadeRotation, pros::Rotation &twoBarRotation,
                         pros::Rotation &clawRotation, Piston &clawPiston)
    : cascadeMotor(cascadeMotor), twoBarMotor(twoBarMotor), intakeMotor(intakeMotor), clawMotor(clawMotor),
      cascadeRotation(cascadeRotation), twoBarRotation(twoBarRotation), clawRotation(clawRotation),
      clawPiston(clawPiston) {}

void ScoringMech::moveCascade(int velocity) { cascadeMotor.move_velocity(velocity); }
void ScoringMech::moveTwoBar(int velocity) {
  twoBarCommand = velocity;
  twoBarMotor.move_velocity(velocity);
}
void ScoringMech::moveIntake(int velocity) { intakeMotor.move_velocity(velocity); }
void ScoringMech::moveClaw(int velocity) { clawMotor.move_velocity(velocity); }

// This robot's claw pneumatic is physically reversed from the generic Piston
// OPEN/CLOSED convention.
void ScoringMech::openClaw() { clawPiston.setValue(Piston::CLOSED); }
void ScoringMech::closeClaw() { clawPiston.setValue(Piston::OPEN); }
void ScoringMech::toggleClaw() { clawPiston.toggle(); }

void ScoringMech::initialize() {
  cascadeMotor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  intakeMotor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  twoBarMotor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  clawMotor.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
  cascadeMotor.move_velocity(0);
  twoBarMotor.move_velocity(0);
  intakeMotor.move_velocity(0);
  clawMotor.move_velocity(0);

  cascadeRotation.reset_position();
  twoBarRotation.reset_position();
  clawRotation.reset_position();

  // The robot physically starts with the clamp closed. LOAD uses an open
  // clamp, so open it after all mechanism positions have been initialized.
  openClaw();
}

bool ScoringMech::isClawCalibrationMode() const { return clawCalibrationMode; }

int ScoringMech::getTwoBarPosition() const { return twoBarRotation.get_position(); }

int ScoringMech::getClawPosition() const { return clawRotation.get_position(); }

int ScoringMech::getCascadePosition() const { return cascadeRotation.get_position(); }

int ScoringMech::getTwoBarCommand() const { return twoBarCommand; }

const char *ScoringMech::getStateName() const {
  switch (currentState) {
  case ScoringState::LOW_POSITION:
    return "LOW";
  case ScoringState::HIGH_POSITION:
    return "HIGH";
  default:
    return "LOAD";
  }
}

const char *ScoringMech::getPhaseName() const {
  switch (currentPhase) {
  case ScoringPhase::LOW_CLOSE_CLAMP:
    return "LOW CLAMP";
  case ScoringPhase::LOW_RETURN_CLAW:
    return "LOW RETURN";
  case ScoringPhase::LOW_PREPARE_CLAW:
    return "LOW CLAW";
  case ScoringPhase::LOW_MOVE:
    return "LOW MOVE";
  case ScoringPhase::LOAD_APPROACH:
    return "LOAD APPROACH";
  case ScoringPhase::LOAD_LEVEL:
    return "LOAD LEVEL";
  case ScoringPhase::LOAD_FINAL:
    return "LOAD FINAL";
  case ScoringPhase::HIGH_PREPARE_CLAW:
    return "HIGH PREP";
  case ScoringPhase::HIGH_MOVE:
    return "HIGH MOVE";
  case ScoringPhase::LOW_TO_HIGH_MOVE_BAR:
    return "L-H BAR";
  case ScoringPhase::LOW_TO_HIGH_LEVEL_CLAW:
    return "L-H CLAW";
  case ScoringPhase::HIGH_TO_LOAD_PREPARE_CLAW:
    return "H-L CLAW";
  case ScoringPhase::HIGH_TO_LOAD_LOWER_CASCADE:
    return "H-L CASC";
  case ScoringPhase::HIGH_TO_LOAD_MOVE_BAR:
    return "H-L BAR";
  default:
    return "IDLE";
  }
}

void ScoringMech::calibration(pros::Controller &controller) {
  cascadeMotor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  twoBarMotor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  intakeMotor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  clawMotor.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);

  cascadeRotation.reset_position();
  twoBarRotation.reset_position();
  clawRotation.reset_position();

  logMessage(DEBUG, "Scoring Mech Calibration\n");
  logMessage(DEBUG, "---------------------------\n");

  while (true) {

    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_UP)) {
      logMessage(DEBUG, "Cascade: %d\n", cascadeRotation.get_position() / 100);
      logMessage(DEBUG, "Two Bar: %d\n", twoBarRotation.get_angle() / 100);
      logMessage(DEBUG, "Claw: %d\n", clawRotation.get_angle() / 100);
      logMessage(DEBUG, "---------------------------\n");
    }
    pros::delay(10);
  }
}

void ScoringMech::opcontrol(pros::Controller &controller) {
  // manual control of intake
  if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
    moveIntake(600);
  } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
    moveIntake(-600);
  } else {
    moveIntake(0);
  }

  // The automatic cascade-raise (LOAD -> HIGH) and cascade-lower (HIGH -> LOAD)
  // phases temporarily own the cascade motor. Otherwise R1/R2 retain normal
  // manual control.
  if (currentPhase != ScoringPhase::HIGH_PREPARE_CLAW && currentPhase != ScoringPhase::HIGH_TO_LOAD_LOWER_CASCADE) {
    if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
      moveCascade(600);
    } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
      moveCascade(-600);
    } else {
      moveCascade(0);
    }
  }

  if (clawCalibrationMode) {
    moveTwoBar(0);
    moveClaw(0);
    return;
  }

  if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_Y)) {
    const int yTwoBarPosition = twoBarRotation.get_position();
    const int yClawPosition = clawRotation.get_position();
    const bool clampIsOpen = !clawPiston.getValue();

    if (currentPhase == ScoringPhase::LOW_CLOSE_CLAMP || currentPhase == ScoringPhase::LOW_RETURN_CLAW) {
      // Ignore another Y press until this close sequence is complete.
    } else if (currentPhase == ScoringPhase::IDLE && clampIsOpen && yTwoBarPosition != PROS_ERR &&
               yClawPosition != PROS_ERR && yTwoBarPosition <= lowClampCloseTwoBarPosition) {
      lowClampReturnPosition = yClawPosition;
      startPhase(ScoringPhase::LOW_CLOSE_CLAMP);
    } else {
      toggleClaw();
    }
  }

  // Consume every X/B edge, but do not start another transition until the
  // current one is complete. This prevents one operation from being replaced
  // by HIGH -> LOW before LOAD -> HIGH has settled.
  const bool xPressed = controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X);
  const bool bPressed = controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B);
  if (currentPhase == ScoringPhase::IDLE) {
    if (xPressed) {
      nextState();
    } else if (bPressed) {
      previousState();
    }
  } else if (bPressed) {
    // B reverses an active transition so a blocked mechanism cannot lock out
    // the driver's state controls.
    previousState();
  }

  const bool manualDownPressed = controller.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN);
  const bool manualUpPressed = controller.get_digital(pros::E_CONTROLLER_DIGITAL_UP);
  const bool manualInputActive = manualDownPressed || manualUpPressed;

  if (manualInputActive) {
    cancelStateControl();
    int manualSpeed = 0;

    if (manualDownPressed) {
      const int twoBarPosition = twoBarRotation.get_position();
      // Positive motor speed decreases the two-bar sensor position.
      if (twoBarPosition == PROS_ERR || twoBarPosition <= twoBarRearLimitPosition) {
        manualSpeed = 0;
      } else if (twoBarPosition <= twoBarRearVerySlowPosition) {
        manualSpeed = twoBarRearVerySlowSpeed;
      } else if (twoBarPosition <= twoBarRearSlowPosition) {
        manualSpeed = twoBarRearSlowSpeed;
      } else {
        manualSpeed = twoBarFullSpeed;
      }
    } else {
      manualSpeed = -twoBarFullSpeed;
    }

    moveTwoBar(manualSpeed);
    clawFollowTwoBar(true);
  } else if (currentPhase != ScoringPhase::IDLE) {
    updateStateMachine();
  } else {
    moveTwoBar(0);
    clawFollowTwoBar(false);
  }
}

void ScoringMech::setState(ScoringState state) {
  requestedState = state;

  if (state == ScoringState::HIGH_POSITION) {
    closeClaw();
  }

  // State control replaces any unfinished manual claw correction.
  twoBarInputWasActive = false;
  clawCorrectionPending = false;
  clawCorrectionActive = false;
  clawCorrectionTarget = 0;

  const int twoBarPosition = twoBarRotation.get_position();
  const int clawPosition = clawRotation.get_position();

  int finalTwoBarTarget = loadTwoBarPosition;
  int finalClawTarget = loadClawPosition;
  if (state == ScoringState::LOW_POSITION) {
    finalTwoBarTarget = lowTwoBarPosition;
    finalClawTarget = lowClawPosition;
  } else if (state == ScoringState::HIGH_POSITION) {
    finalTwoBarTarget = highTwoBarPosition;
    finalClawTarget = highClawPosition;
  }

  const bool alreadyAtState = twoBarPosition != PROS_ERR && clawPosition != PROS_ERR &&
                              std::abs(finalTwoBarTarget - twoBarPosition) <= stateTwoBarTolerance &&
                              std::abs(finalClawTarget - clawPosition) <= stateClawTolerance;
  if (alreadyAtState) {
    currentState = state;
    startPhase(ScoringPhase::IDLE);
    moveTwoBar(0);
    moveClaw(0);
    if (state == ScoringState::LOAD) {
      openClaw();
    }
    return;
  }

  if (state == ScoringState::LOW_POSITION) {
    startPhase(ScoringPhase::LOW_PREPARE_CLAW);
  } else if (state == ScoringState::HIGH_POSITION) {
    if (currentState == ScoringState::LOAD) {
      // closeClaw() was called above. Rotate immediately so the closed clamp
      // cannot trap the claw at its LOAD angle.
      startPhase(ScoringPhase::HIGH_PREPARE_CLAW);
    } else if (currentState == ScoringState::LOW_POSITION) {
      startPhase(ScoringPhase::LOW_TO_HIGH_MOVE_BAR);
    } else {
      startPhase(ScoringPhase::HIGH_MOVE);
    }
  } else if (currentState == ScoringState::HIGH_POSITION) {
    openClaw();
    startPhase(ScoringPhase::HIGH_TO_LOAD_PREPARE_CLAW);
  } else if (twoBarPosition > loadApproachTwoBarPosition) {
    // Above -10000 there is no need to move backward to the approach point.
    startPhase(ScoringPhase::LOAD_FINAL);
  } else {
    startPhase(ScoringPhase::LOAD_APPROACH);
  }
}

// During a transition the mechanism is between states, so step relative to
// the state being moved toward.
ScoringState ScoringMech::effectiveState() const {
  return currentPhase == ScoringPhase::IDLE ? currentState : requestedState;
}

void ScoringMech::nextState() {
  setState(effectiveState() == ScoringState::LOAD ? ScoringState::HIGH_POSITION : ScoringState::LOW_POSITION);
}

void ScoringMech::previousState() {
  setState(effectiveState() == ScoringState::LOW_POSITION ? ScoringState::HIGH_POSITION : ScoringState::LOAD);
}

void ScoringMech::cancelStateControl() {
  if (currentPhase == ScoringPhase::IDLE) {
    return;
  }

  startPhase(ScoringPhase::IDLE);
  moveCascade(0);
  moveTwoBar(0);
  moveClaw(0);
}

void ScoringMech::startPhase(ScoringPhase phase) {
  // Stop the cascade whenever we leave a phase that was driving it directly.
  const bool leavingCascadePhase =
      (currentPhase == ScoringPhase::HIGH_PREPARE_CLAW || currentPhase == ScoringPhase::HIGH_TO_LOAD_LOWER_CASCADE) &&
      phase != currentPhase;
  if (leavingCascadePhase) {
    moveCascade(0);
  }

  currentPhase = phase;
  phaseStartTime = pros::millis();
  phaseStableCycles = 0;
  twoBarPhaseComplete = false;
  highClawSettleStartTime = 0;
  cascadeLastPosition = 0;
  cascadeStallCycles = 0;
  twoBarPositionPID.reset();
  clawPositionPID.reset();
  cascadePositionPID.reset();
}

bool ScoringMech::moveTwoBarTo(int targetPosition, int maximumSpeed, int tolerance) {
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

  int speed = static_cast<int>(std::abs(twoBarPositionPID.update(error)));
  speed = std::clamp(speed, 0, maximumSpeed);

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

  int speed = static_cast<int>(std::abs(clawPositionPID.update(error)));
  speed = std::clamp(speed, 0, maximumSpeed);
  if (minimumSpeed > 0 && speed < minimumSpeed) {
    speed = std::min(minimumSpeed, maximumSpeed);
  }
  moveClaw(sgn(error) * speed);
  return false;
}

// The cascade lowers back to its 0 rest position on the way to LOAD. Positive
// motor output raises the cascade, so lowering is always negative output
// regardless of the rotation sensor's mounting sign. 0 is the mechanical bottom
// set by reset_position() in initialize(), so the exit test on |error| is
// likewise sign-agnostic.
bool ScoringMech::lowerCascadeTo(int targetPosition, int maximumSpeed, int tolerance, int minimumSpeed) {
  const int currentPosition = cascadeRotation.get_position();
  if (currentPosition == PROS_ERR) {
    moveCascade(0);
    return false;
  }

  const int error = targetPosition - currentPosition;
  if (std::abs(error) <= tolerance) {
    moveCascade(0);
    return true;
  }

  // The cascade descends into a hard mechanical stop, and that stop does not
  // necessarily read within tolerance of 0, so also treat "stopped descending
  // for several cycles" as fully down. The check sits below the tolerance test,
  // so it only fires when the cascade is jammed far from the target.
  if (std::abs(currentPosition - cascadeLastPosition) <= cascadeStallDelta) {
    cascadeStallCycles++;
  } else {
    cascadeStallCycles = 0;
  }
  cascadeLastPosition = currentPosition;
  if (cascadeStallCycles >= cascadeStallRequiredCycles) {
    moveCascade(0);
    return true;
  }

  int speed = static_cast<int>(std::abs(cascadePositionPID.update(error)));
  speed = std::clamp(speed, 0, maximumSpeed);
  if (minimumSpeed > 0 && speed < minimumSpeed) {
    speed = std::min(minimumSpeed, maximumSpeed);
  }
  moveCascade(-speed);
  return false;
}

// Shared speed ladder for the two approaches to HIGH (from LOAD and from LOW).
int ScoringMech::highApproachSpeed(int absError) {
  if (absError > highFastError) {
    return highFastSpeed;
  }
  if (absError > highPreciseError) {
    return highMediumSpeed;
  }
  return highPreciseSpeed;
}

// Shared no-reverse two-bar approach: once the two-bar crosses the latch point
// (the target itself when approaching from above, the near edge of the
// tolerance band when approaching from below), the move latches complete and
// the motor is never driven again this phase, so an overshoot is not
// reverse-corrected.
bool ScoringMech::latchedTwoBarApproach(int currentPosition, int targetPosition, int maximumSpeed, int tolerance,
                                        bool fromAbove) {
  const bool crossedLatch =
      fromAbove ? currentPosition <= targetPosition : currentPosition >= targetPosition - tolerance;
  if (crossedLatch) {
    twoBarPhaseComplete = true;
  } else if (!twoBarPhaseComplete) {
    twoBarPhaseComplete = moveTwoBarTo(targetPosition, maximumSpeed, tolerance);
  }

  if (twoBarPhaseComplete) {
    moveTwoBar(0);
  }
  return twoBarPhaseComplete;
}

// Shared shape for phases that hold the two-bar still and drive only the claw.
// Returns true on the cycle the claw settles and the phase advances.
bool ScoringMech::runClawOnlyPhase(int clawTarget, ScoringPhase nextPhase, int tolerance) {
  moveTwoBar(0);
  const bool clawReady = moveClawTo(clawTarget, 100, tolerance);
  if (!phaseIsStable(true, clawReady)) {
    return false;
  }
  startPhase(nextPhase);
  return true;
}

bool ScoringMech::phaseIsStable(bool twoBarReady, bool clawReady) {
  if (twoBarReady && clawReady) {
    phaseStableCycles++;
  } else {
    phaseStableCycles = 0;
  }
  return phaseStableCycles >= stateRequiredStableCycles;
}

void ScoringMech::updateStateMachine() {
  bool twoBarReady = false;
  bool clawReady = false;

  switch (currentPhase) {
  case ScoringPhase::LOW_CLOSE_CLAMP: {
    // At LOW, use a short full-power kick to move the loaded claw, then let
    // PID settle the final error before physically closing the clamp.
    moveTwoBar(0);
    const int clawPosition = clawRotation.get_position();
    if (clawPosition == PROS_ERR) {
      moveClaw(0);
      break;
    }

    const int error = lowClampCloseClawPosition - clawPosition;
    if (pros::millis() - phaseStartTime < lowClampKickTime && std::abs(error) > stateClawTolerance) {
      moveClaw(sgn(error) * lowClampKickSpeed);
      phaseStableCycles = 0;
      break;
    }

    clawReady = moveClawTo(lowClampCloseClawPosition, 100);
    if (phaseIsStable(true, clawReady)) {
      closeClaw();
      startPhase(ScoringPhase::LOW_RETURN_CLAW);
    }
  } break;

  case ScoringPhase::LOW_RETURN_CLAW:
    // After the clamp closes, return the claw to its angle from before Y was
    // pressed.
    runClawOnlyPhase(lowClampReturnPosition, ScoringPhase::IDLE);
    break;

  case ScoringPhase::LOW_PREPARE_CLAW:
    // Put the claw in its final LOW position before moving the two-bar.
    runClawOnlyPhase(lowClawPosition, ScoringPhase::LOW_MOVE);
    break;

  case ScoringPhase::LOW_MOVE: {
    const int twoBarPosition = twoBarRotation.get_position();
    if (twoBarPosition == PROS_ERR) {
      moveTwoBar(0);
      moveClaw(0);
      break;
    }

    const int error = std::abs(lowTwoBarPosition - twoBarPosition);
    const int maximumSpeed = error > lowPreciseError ? lowFastSpeed : lowPreciseSpeed;

    // LOW approaches from above. Move all the way to -29500.
    twoBarReady = latchedTwoBarApproach(twoBarPosition, lowTwoBarPosition, maximumSpeed, stateTwoBarTolerance, true);
    clawReady = moveClawTo(lowClawPosition, 60);
    if (phaseIsStable(twoBarReady, clawReady)) {
      currentState = ScoringState::LOW_POSITION;
      startPhase(ScoringPhase::IDLE);
    }
  } break;

  case ScoringPhase::LOAD_APPROACH:
    twoBarReady = moveTwoBarTo(loadApproachTwoBarPosition, 150);
    moveClaw(0);
    if (phaseIsStable(twoBarReady, true)) {
      startPhase(ScoringPhase::LOAD_LEVEL);
    }
    break;

  case ScoringPhase::LOAD_LEVEL:
    twoBarReady = moveTwoBarTo(loadApproachTwoBarPosition, 60);
    clawReady = moveClawTo(loadClawPosition, 100);
    if (phaseIsStable(twoBarReady, clawReady)) {
      startPhase(ScoringPhase::LOAD_FINAL);
    }
    break;

  case ScoringPhase::LOAD_FINAL:
    twoBarReady = moveTwoBarTo(loadTwoBarPosition, 100);
    clawReady = moveClawTo(loadClawPosition, 60);
    if (phaseIsStable(twoBarReady, clawReady)) {
      currentState = ScoringState::LOAD;
      startPhase(ScoringPhase::IDLE);
      openClaw();
    }
    break;

  case ScoringPhase::HIGH_PREPARE_CLAW: {
    // Rotate the claw to its preparation angle and raise the cascade at a fixed
    // velocity for a fixed time (open-loop). The two-bar waits until the claw
    // has settled and the timed raise has finished.
    moveIntake(600);
    moveTwoBar(0);
    clawReady = moveClawTo(highPrepareClawPosition, 200, stateClawTolerance, highClawMinimumSpeed);

    const bool cascadeRaiseDone = pros::millis() - phaseStartTime >= highCascadeRaiseTime;
    moveCascade(cascadeRaiseDone ? 0 : highCascadeRaiseSpeed);

    if (!clawReady && pros::millis() - phaseStartTime >= highPrepareTimeout) {
      moveCascade(0);
      moveClaw(0);
      startPhase(ScoringPhase::IDLE);
      break;
    }

    moveIntake(0);

    if (cascadeRaiseDone && phaseIsStable(true, clawReady)) {
      startPhase(ScoringPhase::HIGH_MOVE);
    }
  } break;

  case ScoringPhase::HIGH_MOVE: {
    const int twoBarPosition = twoBarRotation.get_position();
    if (twoBarPosition == PROS_ERR) {
      moveTwoBar(0);
      moveClaw(0);
      break;
    }

    const int signedTwoBarError = highTwoBarPosition - twoBarPosition;

    // Move both mechanisms together. As the two-bar travels from LOAD to
    // HIGH, the claw target changes smoothly from -7500 to 13500.
    const float progress =
        std::clamp(static_cast<float>(-twoBarPosition) / static_cast<float>(-highTwoBarPosition), 0.0f, 1.0f);
    const int movingClawTarget =
        static_cast<int>(highPrepareClawPosition + progress * (highClawPosition - highPrepareClawPosition));

    if (signedTwoBarError < -highFastError) {
      // Use full power only while approaching HIGH from the LOAD side. If
      // the two-bar overshoots HIGH, the PID below must correct upward.
      moveTwoBar(loadToHighFullSpeed);
      twoBarReady = false;
    } else {
      twoBarReady = moveTwoBarTo(highTwoBarPosition, highApproachSpeed(std::abs(signedTwoBarError)));
    }
    clawReady = moveClawTo(movingClawTarget, 150, stateClawTolerance, highClawMinimumSpeed);

    if (twoBarReady && !clawReady) {
      if (highClawSettleStartTime == 0) {
        highClawSettleStartTime = pros::millis();
      } else if (pros::millis() - highClawSettleStartTime >= highClawSettleTimeout) {
        // Finish safely instead of holding every state control hostage to a
        // physically blocked claw.
        moveClaw(0);
        currentState = ScoringState::HIGH_POSITION;
        startPhase(ScoringPhase::IDLE);
        break;
      }
    } else if (!twoBarReady) {
      highClawSettleStartTime = 0;
    }

    if (phaseIsStable(twoBarReady, clawReady)) {
      currentState = ScoringState::HIGH_POSITION;
      startPhase(ScoringPhase::IDLE);
    }
  } break;

  case ScoringPhase::LOW_TO_HIGH_MOVE_BAR: {
    const int twoBarPosition = twoBarRotation.get_position();
    if (twoBarPosition == PROS_ERR) {
      moveTwoBar(0);
      moveClaw(0);
      break;
    }

    // LOW approaches HIGH from below.
    twoBarReady = latchedTwoBarApproach(twoBarPosition, highTwoBarPosition,
                                        highApproachSpeed(std::abs(highTwoBarPosition - twoBarPosition)),
                                        stateTwoBarTolerance, false);
    clawReady = moveClawTo(lowClawPosition, 60);
    if (phaseIsStable(twoBarReady, clawReady)) {
      startPhase(ScoringPhase::LOW_TO_HIGH_LEVEL_CLAW);
    }
  } break;

  case ScoringPhase::LOW_TO_HIGH_LEVEL_CLAW:
    if (runClawOnlyPhase(highClawPosition, ScoringPhase::IDLE)) {
      currentState = ScoringState::HIGH_POSITION;
    }
    break;

  case ScoringPhase::HIGH_TO_LOAD_PREPARE_CLAW:
    // The claw was opened when this transition started. Rotate it precisely to
    // zero before lowering the cascade.
    runClawOnlyPhase(loadClawPosition, ScoringPhase::HIGH_TO_LOAD_LOWER_CASCADE, loadReturnClawTolerance);
    break;

  case ScoringPhase::HIGH_TO_LOAD_LOWER_CASCADE:
    // Bring the cascade fully down before the two-bar is allowed to move. Hold
    // the two-bar still and keep the claw at its LOAD angle meanwhile. The claw
    // was already placed at LOAD in the previous phase, so advancement is gated
    // on the cascade alone.
    moveTwoBar(0);
    moveClawTo(loadClawPosition, 60, loadReturnClawTolerance);
    {
      const bool cascadeReady = lowerCascadeTo(highToLoadCascadePosition, highToLoadCascadeMaxSpeed,
                                               highToLoadCascadeTolerance, highToLoadCascadeMinSpeed);

      if (!cascadeReady && pros::millis() - phaseStartTime >= highToLoadCascadeTimeout) {
        // Never release the two-bar while the cascade is still up: abort the
        // transition and stop everything instead.
        moveCascade(0);
        moveTwoBar(0);
        moveClaw(0);
        startPhase(ScoringPhase::IDLE);
        break;
      }

      if (phaseIsStable(cascadeReady, true)) {
        startPhase(ScoringPhase::HIGH_TO_LOAD_MOVE_BAR);
      }
    }
    break;

  case ScoringPhase::HIGH_TO_LOAD_MOVE_BAR: {
    const int twoBarPosition = twoBarRotation.get_position();
    if (twoBarPosition == PROS_ERR) {
      moveTwoBar(0);
      moveClaw(0);
      break;
    }

    const int error = std::abs(loadTwoBarPosition - twoBarPosition);
    const int maximumSpeed = error > loadReturnPreciseError ? loadReturnFastSpeed : loadReturnPreciseSpeed;

    // LOAD is approached from negative positions.
    twoBarReady = latchedTwoBarApproach(twoBarPosition, loadTwoBarPosition, maximumSpeed, loadReturnTolerance, false);
    clawReady = moveClawTo(loadClawPosition, 60, loadReturnClawTolerance);
    if (phaseIsStable(twoBarReady, clawReady)) {
      currentState = ScoringState::LOAD;
      startPhase(ScoringPhase::IDLE);
      openClaw();
    }
  } break;

  default:
    moveTwoBar(0);
    moveClaw(0);
    break;
  }
}

void ScoringMech::resetClawCorrection() {
  clawCorrectionPending = false;
  clawCorrectionActive = false;
  clawCorrectionTarget = 0;
}

void ScoringMech::clawFollowTwoBar(bool twoBarInputActive) {
  const int twoBarPosition = twoBarRotation.get_position();
  const int clawPosition = clawRotation.get_position();

  if (twoBarPosition == PROS_ERR || clawPosition == PROS_ERR) {
    twoBarInputWasActive = twoBarInputActive;
    resetClawCorrection();
    moveClaw(0);
    return;
  }

  if (twoBarInputActive) {
    twoBarInputWasActive = true;
    resetClawCorrection();
    moveClaw(0);
    return;
  }

  const bool justReleasedTwoBar = twoBarInputWasActive;
  twoBarInputWasActive = false;

  if (justReleasedTwoBar) {
    if (twoBarPosition <= clawFollowRearEnterPosition) {
      clawCorrectionPending = true;
      clawCorrectionActive = false;
      clawPendingLastTwoBarPosition = twoBarPosition;
      clawPendingStableCycles = 0;
    } else {
      resetClawCorrection();
    }
    moveClaw(0);
    return;
  }

  if (twoBarPosition > clawFollowRearEnterPosition) {
    resetClawCorrection();
    moveClaw(0);
    return;
  }

  if (!clawCorrectionPending && !clawCorrectionActive) {
    moveClaw(0);
    return;
  }

  const int positionChange = std::abs(twoBarPosition - clawPendingLastTwoBarPosition);
  clawPendingLastTwoBarPosition = twoBarPosition;
  if (positionChange <= clawPendingStableDelta) {
    clawPendingStableCycles++;
  } else {
    clawPendingStableCycles = 0;
  }

  const bool twoBarStable = clawPendingStableCycles >= clawPendingRequiredCycles;
  clawCorrectionTarget = twoBarPosition + clawFollowOffset;

  if (clawCorrectionPending) {
    if (!twoBarStable) {
      moveClaw(0);
      return;
    }
    clawCorrectionPending = false;
    clawCorrectionActive = true;
  }

  // The correction drive is the same P-move the state machine uses; the claw
  // gain lives in clawPositionPID.
  if (moveClawTo(clawCorrectionTarget, clawSettleMaxSpeed, clawSettleStopError, clawSettleMinSpeed) && twoBarStable) {
    clawCorrectionActive = false;
  }
}
