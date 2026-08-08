#pragma once

#include "barc/intake.hpp"
#include "barc/piston.hpp"
#include "pros/motors.hpp"
#include "pros/rotation.hpp"
#include <cstdint>

namespace barc {

enum class ScoringState { LOAD, HIGH_POSITION, LOW_POSITION, MANUAL };

enum class GoalType { ALLIANCE = 0, NEUTRAL, CENTER };

enum class ScoreType { WITHOUT_PIN, WITH_PIN };

enum class ScoringPhase {
  IDLE,
  LOAD_TO_HIGH_PREPARE,
  LOAD_TO_HIGH_MOVE,
  LOAD_TO_LOW_MOVE,
  LOAD_TO_LOW_SAFE_MOVE,
  LOW_TO_LOAD_MOVE,
  HIGH_TO_LOW_MOVE,
  LOW_TO_HIGH_MOVE,
  HIGH_TO_LOAD_PREPARE,
  HIGH_TO_LOAD_MOVE,
  LOW_CLAW_CLOSE,
  LOW_CLAW_RETURN,
  FIX_CLAW_MATCH_LOADING,
  FAULT
};

class ScoringMech {
public:
  ScoringMech(pros::Motor &cascadeMotor, pros::Motor &twoBarMotor, pros::Motor &clawMotor,
              pros::Rotation &cascadeRotation, pros::Rotation &twoBarRotation, pros::Rotation &clawRotation,
              Piston &clawPiston, Intake &intake);

  void initialize();
  void update();

  void nextState();
  void previousState();
  void moveLoadToLow(int clawPosition, int cascadePosition);
  void moveLoadToLowSafe(int clawPosition, int cascadePosition);
  void moveLowToLoad();

  void toggleClaw();
  void toggleClawPiston();

  // Driver A: re-seat the claw at its LOW position for match loading. Only acts
  // while the mechanism is idle in the LOW state.
  void fixClawMatchLoading();

  void manualTwoBarUp();
  void manualTwoBarDown();
  void stopManualTwoBar();
  void manualCascadeUp();
  void manualCascadeDown();
  void stopManualCascade();

  bool isUsingIntake() const;
  bool isUsingCascade() const;
  int getTwoBarPosition() const;
  int getClawPosition() const;
  int getCascadePosition() const;
  int getTwoBarCommand() const;
  const char *getStateName() const;
  const char *getPhaseName() const;

  void callibrate(pros::Controller &controller);

  void simpleCascade(int targetPosition);
  void moveTwoBarAndClawToPosition(int twoBarPosition, int clawPosition);
  void moveClawToPosition(int targetPosition);

  // Requests a background cascade move to an arbitrary position, using the same
  // proportional control as the HIGH->LOAD cascade move. Runs concurrently with
  // state transitions that do not drive the cascade (e.g. HIGH -> LOW), and
  // yields to the ones that do (the LOAD<->HIGH prepares).
  void moveCascadeToPosition(int targetPosition);

  void moveCascadeToScore(GoalType type, ScoringState state, ScoreType scoreType, int pinNumber);

  void startAutonControlTask();
  pros::Task *autonControlTask = nullptr;

  void openClaw();
  void closeClaw();
  void cancel();
  void autonScore();

  ScoringState currentState = ScoringState::LOAD;
  ScoringPhase currentPhase = ScoringPhase::IDLE;

private:
  enum class ManualTwoBarCommand { STOP, UP, DOWN };
  enum class ClawAdjustment { OFF, WAITING_FOR_TWO_BAR, MOVING_CLAW };
  enum class FaultReason { NONE, SENSOR, MOVEMENT_TIMEOUT, CASCADE_TIMEOUT, CLAW_TIMEOUT };

  pros::Motor &cascadeMotor;
  pros::Motor &twoBarMotor;
  pros::Motor &clawMotor;
  pros::Rotation &cascadeRotation;
  pros::Rotation &twoBarRotation;
  pros::Rotation &clawRotation;
  Piston &clawPiston;
  Intake &intake;

  ManualTwoBarCommand manualTwoBarCommand = ManualTwoBarCommand::STOP;
  ClawAdjustment clawAdjustment = ClawAdjustment::OFF;
  FaultReason faultReason = FaultReason::NONE;

  std::uint32_t phaseStartTime = 0;
  std::uint32_t highClawSettleStartTime = 0;
  int stableCycles = 0;
  int twoBarCommand = 0;
  bool twoBarReachedTarget = false;
  bool cascadeFinished = false;
  bool loadToLowRequested = false;
  bool lowToLoadClawReady = false;
  int loadToLowClawPosition = 0;
  int loadToLowFinalCascadePosition = 0;

  int cascadeStartPosition = 0;
  int cascadeStoppedCycles = 0;
  int cascadeTargetPosition = 0;
  bool cascadeControlActive = false;

  // Set while an autonomous helper owns the claw, so update() leaves it alone.
  bool autonTwoBarOverride = false;
  bool autonClawOverride = false;

  bool twoBarWasMoving = false;
  int lastTwoBarPosition = 0;
  int twoBarStoppedCycles = 0;

  void moveCascade(int velocity);
  void moveTwoBar(int velocity);
  void moveClaw(int velocity);
  void stopAll();

  void startPhase(ScoringPhase phase);
  void updateStateMachine();
  void enterFault(FaultReason reason);
  bool phaseHasTimedOut(std::uint32_t timeout) const;
  void clearFaultToManual();
  void startNextStateFromPosition(int highBoundary);
  void startPreviousStateFromPosition(int highBoundary);
  void updateLoadToHighPrepare();
  void updateLoadToHighMove();
  void updateLoadToLowMove();
  void updateLoadToLowSafeMove();
  void updateLowToLoadMove();
  void updateHighToLowMove();
  void updateLowToHighMove();
  void updateHighToLoadPrepare();
  void updateHighToLoadMove();
  void updateLowClawClose();
  void updateLowClawReturn();
  void updateFixClawMatchLoading();
  void updateCascadeControl();

  bool moveTwoBarTo(int targetPosition, int maximumSpeed, int tolerance, int minimumSpeed = 0);
  bool moveClawTo(int targetPosition, int maximumSpeed, int tolerance, int minimumSpeed = 0);
  bool lowerCascadeTo(int targetPosition, int maximumSpeed, int tolerance, int minimumSpeed);
  bool phaseIsStable(bool twoBarReady, bool clawReady);
  static int highTwoBarSpeed(int absoluteError);

  void updateManualTwoBar();
  void stopClawAdjustment();
  void updateClawAdjustment(bool manualInputActive);
};

} // namespace barc
