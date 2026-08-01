#include "barc/scoringMech.hpp"
#include "barc/log.hpp"
#include "pros/error.h"
#include "pros/rtos.hpp"
#include <algorithm>
#include <cmath>
using namespace std;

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

void ScoringMech::setCascadeBrakeMode(pros::motor_brake_mode_e brakeMode) { cascadeMotor.set_brake_mode(brakeMode); }
void ScoringMech::setTwoBarBrakeMode(pros::motor_brake_mode_e brakeMode) { twoBarMotor.set_brake_mode(brakeMode); }
void ScoringMech::setIntakeBrakeMode(pros::motor_brake_mode_e brakeMode) { intakeMotor.set_brake_mode(brakeMode); }
void ScoringMech::setClawBrakeMode(pros::motor_brake_mode_e brakeMode) { clawMotor.set_brake_mode(brakeMode); }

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

int ScoringMech::getTwoBarCommand() const { return twoBarCommand; }

int ScoringMech::getClawCorrectionTarget() const { return clawCorrectionTarget; }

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

  // Automatic LOAD -> HIGH preparation temporarily owns the cascade motor.
  // Otherwise R1/R2 retain normal manual control.
  if (currentPhase != ScoringPhase::HIGH_PREPARE_CLAW) {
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

  const int twoBarPosition = twoBarRotation.get_position();
  const bool manualDownPressed = controller.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN);
  const bool manualUpPressed = controller.get_digital(pros::E_CONTROLLER_DIGITAL_UP);
  const bool manualInputActive = manualDownPressed || manualUpPressed;

  if (manualInputActive) {
    cancelStateControl();
    int manualSpeed = 0;

    if (manualDownPressed) {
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

void ScoringMech::nextState() {
  const ScoringState startingState = currentPhase == ScoringPhase::IDLE ? currentState : requestedState;

  if (startingState == ScoringState::LOAD) {
    setState(ScoringState::HIGH_POSITION);
  } else {
    setState(ScoringState::LOW_POSITION);
  }
}

void ScoringMech::previousState() {
  const ScoringState startingState = currentPhase == ScoringPhase::IDLE ? currentState : requestedState;

  if (startingState == ScoringState::LOW_POSITION) {
    setState(ScoringState::HIGH_POSITION);
  } else {
    setState(ScoringState::LOAD);
  }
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
  if (currentPhase == ScoringPhase::HIGH_PREPARE_CLAW && phase != ScoringPhase::HIGH_PREPARE_CLAW) {
    moveCascade(0);
  }

  currentPhase = phase;
  phaseStartTime = pros::millis();
  phaseStableCycles = 0;
  twoBarPhaseComplete = false;
  highClawSettleStartTime = 0;
  twoBarPositionPID.reset();
  clawPositionPID.reset();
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
  moveTwoBar(error < 0 ? speed : -speed);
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
  moveClaw(error > 0 ? speed : -speed);
  return false;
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
      clawMotor.move_voltage(error > 0 ? lowClampKickVoltage : -lowClampKickVoltage);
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
    moveTwoBar(0);
    clawReady = moveClawTo(lowClampReturnPosition, 100);
    if (phaseIsStable(true, clawReady)) {
      startPhase(ScoringPhase::IDLE);
    }
    break;

  case ScoringPhase::LOW_PREPARE_CLAW:
    // Put the claw in its final LOW position before moving the two-bar.
    moveTwoBar(0);
    clawReady = moveClawTo(lowClawPosition, 100);
    if (phaseIsStable(true, clawReady)) {
      startPhase(ScoringPhase::LOW_MOVE);
    }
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

    // LOW approaches from above. Move all the way to -29500, then stop and
    // never reverse the motor to correct an overshoot.
    if (twoBarPosition <= lowTwoBarPosition) {
      twoBarPhaseComplete = true;
    } else if (!twoBarPhaseComplete) {
      twoBarPhaseComplete = moveTwoBarTo(lowTwoBarPosition, maximumSpeed);
    }

    // Once LOW enters the ±300 centidegree target range, never restart its
    // PID. A small amount of mechanical settling is acceptable here.
    if (twoBarPhaseComplete) {
      moveTwoBar(0);
    }
    twoBarReady = twoBarPhaseComplete;
    clawReady = moveClawTo(lowClawPosition, 60);
  }
    if (phaseIsStable(twoBarReady, clawReady)) {
      currentState = ScoringState::LOW_POSITION;
      startPhase(ScoringPhase::IDLE);
    }
    break;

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
    // Raise the cascade for the entire time the claw rotates to its preparation
    // angle. The two-bar waits until the claw has settled.
    moveTwoBar(0);
    clawReady = moveClawTo(highPrepareClawPosition, 100, stateClawTolerance, highClawMinimumSpeed);
    cascadeMotor.move_voltage(highCascadeRaiseVoltage);

    if (!clawReady && pros::millis() - phaseStartTime >= highPrepareTimeout) {
      moveCascade(0);
      moveClaw(0);
      startPhase(ScoringPhase::IDLE);
      break;
    }

    if (phaseIsStable(true, clawReady)) {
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
    const int twoBarError = std::abs(signedTwoBarError);
    int twoBarMaximumSpeed = highPreciseSpeed;
    if (twoBarError > highFastError) {
      twoBarMaximumSpeed = highFastSpeed;
    } else if (twoBarError > highPreciseError) {
      twoBarMaximumSpeed = highMediumSpeed;
    }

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
      twoBarReady = moveTwoBarTo(highTwoBarPosition, twoBarMaximumSpeed);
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
  }

    if (phaseIsStable(twoBarReady, clawReady)) {
      currentState = ScoringState::HIGH_POSITION;
      startPhase(ScoringPhase::IDLE);
    }
    break;

  case ScoringPhase::LOW_TO_HIGH_MOVE_BAR: {
    const int twoBarPosition = twoBarRotation.get_position();
    if (twoBarPosition == PROS_ERR) {
      moveTwoBar(0);
      moveClaw(0);
      break;
    }

    const int error = std::abs(highTwoBarPosition - twoBarPosition);
    int maximumSpeed = highPreciseSpeed;
    if (error > highFastError) {
      maximumSpeed = highFastSpeed;
    } else if (error > highPreciseError) {
      maximumSpeed = highMediumSpeed;
    }

    // LOW approaches HIGH from below. Stop permanently at the near edge of
    // the ±300 range instead of reversing after an overshoot.
    if (twoBarPosition >= highTwoBarPosition - stateTwoBarTolerance) {
      twoBarPhaseComplete = true;
    } else if (!twoBarPhaseComplete) {
      twoBarPhaseComplete = moveTwoBarTo(highTwoBarPosition, maximumSpeed);
    }

    if (twoBarPhaseComplete) {
      moveTwoBar(0);
    }
    twoBarReady = twoBarPhaseComplete;
    clawReady = moveClawTo(lowClawPosition, 60);
  }

    if (phaseIsStable(twoBarReady, clawReady)) {
      startPhase(ScoringPhase::LOW_TO_HIGH_LEVEL_CLAW);
    }
    break;

  case ScoringPhase::LOW_TO_HIGH_LEVEL_CLAW:
    moveTwoBar(0);
    clawReady = moveClawTo(highClawPosition, 100);
    if (phaseIsStable(true, clawReady)) {
      currentState = ScoringState::HIGH_POSITION;
      startPhase(ScoringPhase::IDLE);
    }
    break;

  case ScoringPhase::HIGH_TO_LOAD_PREPARE_CLAW:
    // The claw was opened when this transition started. Rotate it precisely to
    // zero before moving the two-bar.
    moveTwoBar(0);
    clawReady = moveClawTo(loadClawPosition, 100, loadReturnClawTolerance);
    if (phaseIsStable(true, clawReady)) {
      startPhase(ScoringPhase::HIGH_TO_LOAD_MOVE_BAR);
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

    // LOAD is approached from negative positions. Stop permanently inside
    // the final 100-centidegree range and never reverse-correct.
    if (twoBarPosition >= loadTwoBarPosition - loadReturnTolerance) {
      twoBarPhaseComplete = true;
    } else if (!twoBarPhaseComplete) {
      twoBarPhaseComplete = moveTwoBarTo(loadTwoBarPosition, maximumSpeed, loadReturnTolerance);
    }

    if (twoBarPhaseComplete) {
      moveTwoBar(0);
    }
    twoBarReady = twoBarPhaseComplete;
    clawReady = moveClawTo(loadClawPosition, 60, loadReturnClawTolerance);
  }

    if (phaseIsStable(twoBarReady, clawReady)) {
      currentState = ScoringState::LOAD;
      startPhase(ScoringPhase::IDLE);
      openClaw();
    }
    break;

  default:
    moveTwoBar(0);
    moveClaw(0);
    break;
  }
}

void ScoringMech::clawFollowTwoBar(bool twoBarInputActive) {
  const int twoBarPosition = twoBarRotation.get_position();
  const int clawPosition = clawRotation.get_position();

  if (twoBarPosition == PROS_ERR || clawPosition == PROS_ERR) {
    twoBarInputWasActive = twoBarInputActive;
    clawCorrectionPending = false;
    clawCorrectionActive = false;
    clawCorrectionTarget = 0;
    moveClaw(0);
    return;
  }

  if (twoBarInputActive) {
    twoBarInputWasActive = true;
    clawCorrectionPending = false;
    clawCorrectionActive = false;
    clawCorrectionTarget = 0;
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
      clawCorrectionPending = false;
      clawCorrectionActive = false;
      clawCorrectionTarget = 0;
    }
    moveClaw(0);
    return;
  }

  if (twoBarPosition > clawFollowRearEnterPosition) {
    clawCorrectionPending = false;
    clawCorrectionActive = false;
    clawCorrectionTarget = 0;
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

  const int error = clawCorrectionTarget - clawPosition;
  if (std::abs(error) <= clawSettleStopError) {
    if (twoBarStable) {
      clawCorrectionActive = false;
    }
    moveClaw(0);
    return;
  }

  int speed = static_cast<int>(error * clawFollowKP);
  speed = std::clamp(speed, -clawSettleMaxSpeed, clawSettleMaxSpeed);
  if (std::abs(speed) < clawSettleMinSpeed) {
    speed = error > 0 ? clawSettleMinSpeed : -clawSettleMinSpeed;
  }
  moveClaw(speed);
}
