#pragma once

#include "barc/pid.hpp"
#include "barc/piston.hpp"
#include "pros/motors.hpp"
#include "pros/rotation.hpp"
#include <cstdint>

namespace barc {

enum class ScoringState { LOAD, LOW_POSITION, HIGH_POSITION };

enum class ScoringPhase {
  IDLE,
  LOW_CLOSE_CLAMP,
  LOW_RETURN_CLAW,
  LOW_PREPARE_CLAW,
  LOW_MOVE,
  LOAD_APPROACH,
  LOAD_LEVEL,
  LOAD_FINAL,
  HIGH_PREPARE_CLAW,
  HIGH_MOVE,
  LOW_TO_HIGH_MOVE_BAR,
  LOW_TO_HIGH_LEVEL_CLAW,
  HIGH_TO_LOAD_PREPARE_CLAW,
  HIGH_TO_LOAD_MOVE_BAR
};

class ScoringMech {
public:
  ScoringMech(pros::Motor &cascadeMotor, pros::Motor &twoBarMotor, pros::Motor &intakeMotor, pros::Motor &clawMotor,
              pros::Rotation &cascadeRotation, pros::Rotation &twoBarRotation, pros::Rotation &clawRotation,
              Piston &clawPiston);

  void moveCascade(int velocity);
  void moveTwoBar(int velocity);
  void moveIntake(int velocity);
  void moveClaw(int velocity);

  void openClaw();
  void closeClaw();
  void toggleClaw();

  void initialize();
  void calibration(pros::Controller &controller);
  void opcontrol(pros::Controller &controller);

  bool isClawCalibrationMode() const;
  int getTwoBarPosition() const;
  int getClawPosition() const;
  int getTwoBarCommand() const;
  const char *getStateName() const;
  const char *getPhaseName() const;

  void setState(ScoringState state);
  void nextState();
  void previousState();
  void cancelStateControl();

private:
  pros::Motor &cascadeMotor;
  pros::Motor &twoBarMotor;
  pros::Motor &intakeMotor;
  pros::Motor &clawMotor;

  pros::Rotation &cascadeRotation;
  pros::Rotation &twoBarRotation;
  pros::Rotation &clawRotation;

  Piston &clawPiston;

  bool clawCalibrationMode = false;

  ScoringState currentState = ScoringState::LOAD;
  ScoringState requestedState = ScoringState::LOAD;
  ScoringPhase currentPhase = ScoringPhase::IDLE;
  std::uint32_t phaseStartTime = 0;
  int phaseStableCycles = 0;
  bool twoBarPhaseComplete = false;

  // Start gently: proportional control only. Integral is intentionally zero
  // because it can build up and cause oscillation near the target.
  PID twoBarPositionPID{0.01f, 0.0f, 0.0f};
  PID clawPositionPID{0.02f, 0.0f, 0.0f};

  bool twoBarInputWasActive = false;
  bool clawCorrectionPending = false;
  bool clawCorrectionActive = false;
  int twoBarCommand = 0;
  int clawCorrectionTarget = 0;
  int clawPendingLastTwoBarPosition = 0;
  int clawPendingStableCycles = 0;
  int lowClampReturnPosition = 0;
  std::uint32_t highClawSettleStartTime = 0;

  // Claw-follow tuning values. Rotation sensor positions are in centidegrees.
  // Calibration: {-14000, 13000}, {-16000, 11000},
  // {-18000, 9000}, {-20000, 7000}, {-29500, -2500}.
  static constexpr int clawFollowRearEnterPosition = -12000;
  static constexpr int clawFollowOffset = 27000;
  static constexpr int clawSettleMaxSpeed = 100;
  static constexpr int clawSettleMinSpeed = 15;
  static constexpr int clawSettleStopError = 300;
  static constexpr int clawPendingStableDelta = 50;
  static constexpr int clawPendingRequiredCycles = 5;

  static constexpr int twoBarRearSlowPosition = -25000;
  static constexpr int twoBarRearVerySlowPosition = -29000;
  static constexpr int twoBarRearLimitPosition = -29500;
  static constexpr int twoBarRearSlowSpeed = 175;
  static constexpr int twoBarRearVerySlowSpeed = 60;
  static constexpr int twoBarFullSpeed = 200;

  static constexpr int stateTwoBarTolerance = 400;
  static constexpr int stateClawTolerance = 300;
  static constexpr int stateRequiredStableCycles = 5;

  static constexpr int loadTwoBarPosition = 0;
  static constexpr int loadClawPosition = 0;
  static constexpr int lowTwoBarPosition = -29500;
  static constexpr int lowClawPosition = -2500;
  static constexpr int lowClampCloseTwoBarPosition = -27500;
  static constexpr int lowClampCloseClawPosition = 1000;
  static constexpr int lowClampKickVoltage = 12000;
  static constexpr int lowClampKickTime = 150;
  static constexpr int loadApproachTwoBarPosition = -10000;
  static constexpr int highTwoBarPosition = -14000;
  static constexpr int highPrepareClawPosition = -7500;
  static constexpr int highClawPosition = 13500;
  static constexpr int highCascadeRaiseVoltage = 12000;
  static constexpr int highClawMinimumSpeed = 30;
  static constexpr int highPrepareTimeout = 1500;
  static constexpr int highClawSettleTimeout = 1000;

  static constexpr int highFastError = 4000;
  static constexpr int highPreciseError = 2500;
  static constexpr int loadToHighFullSpeed = 180;
  static constexpr int highFastSpeed = 150;
  static constexpr int highMediumSpeed = 80;
  static constexpr int highPreciseSpeed = 30;

  // LOW has only two speeds: fast travel and a slow final approach.
  static constexpr int lowPreciseError = 4000;
  static constexpr int lowFastSpeed = 100;
  static constexpr int lowPreciseSpeed = 30;

  static constexpr int loadReturnTolerance = 100;
  static constexpr int loadReturnPreciseError = 2500;
  static constexpr int loadReturnFastSpeed = 60;
  static constexpr int loadReturnPreciseSpeed = 20;
  static constexpr int loadReturnClawTolerance = 100;

  void startPhase(ScoringPhase phase);
  bool moveTwoBarTo(int targetPosition, int maximumSpeed, int tolerance = stateTwoBarTolerance);
  bool moveClawTo(int targetPosition, int maximumSpeed, int tolerance = stateClawTolerance, int minimumSpeed = 0);
  bool phaseIsStable(bool twoBarReady, bool clawReady);

  ScoringState effectiveState() const;
  static int highApproachSpeed(int absError);
  bool latchedTwoBarApproach(int currentPosition, int targetPosition, int maximumSpeed, int tolerance,
                             bool fromAbove);
  bool runClawOnlyPhase(int clawTarget, ScoringPhase nextPhase, int tolerance = stateClawTolerance);
  void resetClawCorrection();
  void updateStateMachine();
  void clawFollowTwoBar(bool twoBarInputActive);
};

} // namespace barc
