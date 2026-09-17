#pragma once

#include "barc/intake.hpp"
#include "barc/piston.hpp"
#include "pros/motors.hpp"
#include "pros/rtos.hpp"

namespace barc {

class ScoringMech {
public:
  enum class Mode { ATTACK, SCORING };

  ScoringMech(pros::Motor cascadeLeft, pros::Motor cascadeRight, pros::Motor intakeMotor, barc::Piston clawPiston,
              barc::Piston raisePiston, barc::Piston rollerPiston);

  void initialize();
  void moveIntake(int voltage);

  void moveCascadeUp();
  void moveCascadeDown();
  void stopCascade();
  void moveCascade();

  void toggleClaw();
  void setClaw(bool open);
  void releaseClawButton();
  void toggleRaise();
  void setRaise(bool open);
  void toggleRollers();

  void setMode(Mode mode);
  void switchMode();
  void lowerCascade();

  void moveCascadeTo(int position);
  void moveToLoad();
  void resetCascade();
  void zeroCascade();
  void waitForCascade(int timeoutMs);
  bool cascadeSkewed();

  void startCascadeTask();
  void stopCascadeTask();

private:
  pros::RecursiveMutex cascadeMutex;
  pros::Task *cascadeTask = nullptr;
  bool cascadeTaskEnabled = false;

  int targetCascadeVelocity = 0;
  int targetCascadeVoltage = 0;
  int cascadeTargetPosition = 0;
  bool cascadeAuto = false;
  int cascadeAutoCycles = 0;
  int cascadeAutoStallCycles = 0;
  bool cascadeClawLiftArmed = false;
  bool cascadeClawLiftPending = false;
  bool cascadeLowerOnly = false;
  Mode mode = Mode::ATTACK;

  enum class CascadeLoadStage {
    NONE,
    DESCEND,
    LEAD,
    SETTLE,
    REBALANCE,
  };

  enum class CascadeBottomStage {
    IDLE,
    WAITING_FOR_STOP,
    BALANCING,
    TENSIONING,
    COMPLETE,
  };

  bool bottomSequenceActive() const;
  bool bottomSafetyStopped() const;
  bool cascadeBusy() const;
  bool finishUpRampDown();
  bool updateBottomFinish(double leftPosition, double rightPosition);
  bool balanceBottomSpools(double leftPosition, double rightPosition);
  void tensionBottomSpools(double leftPosition, double rightPosition);
  void finishBottom(double leftPosition, double rightPosition);
  void stepDescent(double position);
  void stepAscent(int maxRpm);
  void updateRebalance();
  void endLoad(const char *reason);
  void updateLoadStage(double leftPosition, double rightPosition, double error);
  void updateAutomaticMove(double leftPosition, double rightPosition, double average);
  void endAutomaticMove(const char *reason, double leftPosition, double rightPosition);
  void updateCascadeTelemetry(double leftPosition, double rightPosition, int rightCommand, int leftCommand,
                              int correction, int rightTargetRpm, int leftTargetRpm, int upSyncCorrection,
                              bool bottomCoasting, bool brakeModeChanged);
  void driveCascadeVoltage(int leftVoltage, int rightVoltage);

  CascadeBottomStage cascadeBottomStage = CascadeBottomStage::IDLE;
  int cascadeBottomCycles = 0;
  int cascadeBottomWaitCycles = 0;
  int cascadeBottomLeftResistanceCycles = 0;
  int cascadeBottomRightResistanceCycles = 0;
  double cascadeBottomLeftStart = 0;
  double cascadeBottomRightStart = 0;
  bool cascadeDownPressed = false;

  CascadeLoadStage cascadeLoadStage = CascadeLoadStage::NONE;
  int cascadeLoadCycles = 0;
  int cascadeLoadStallCycles = 0;
  double cascadeLoadBalanceTarget = 0;

  bool cascadeAtTop = false;
  int cascadeUpStallCycles = 0;
  int cascadeLogCounter = 0;

  pros::Motor cascadeLeft;
  pros::Motor cascadeRight;
  Intake intake;
  Piston clawPiston;
  Piston raisePiston;
  Piston rollerPiston;
};

} // namespace barc
