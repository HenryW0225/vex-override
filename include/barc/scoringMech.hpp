#pragma once

#include "barc/intake.hpp"
#include "barc/piston.hpp"
#include "pros/motors.hpp"

namespace barc {

class ScoringMech {
public:
  ScoringMech(pros::Motor cascadeLeft, pros::Motor cascadeRight, pros::Motor intakeMotor, barc::Piston clawPiston,
              barc::Piston raisePiston);

  void initialize();
  void moveIntake(int voltage);

  void moveCascadeUp();
  void moveCascadeDown();
  void stopCascade();
  void moveCascade();

  void calibrateLeft();
  void calibrateRight();

  void toggleClaw();
  void toggleRaise();

  void moveCascadeTo(int position);
  void moveCascadeTo(int position, int maxRpm, int minRpm, double gain);
  void moveToLoad();
  void resetCascade();
  void waitForCascade(int timeoutMs);

  int targetCascadeVelocity = 0;
  int targetCascadeVoltage = 0;
  int cascadeTargetPosition = 0;
  bool cascadeAuto = false;
  int cascadeAutoCycles = 0;
  int cascadeMoveMax = 0;
  int cascadeMoveMin = 0;
  double cascadeMoveK = 0;

private:
  enum class CascadeBottomStage {
    NORMAL,
    BRAKING,
    BALANCING,
    TENSIONING,
    CALIBRATE_TENSION,
  };

  enum class CascadeLoadStage {
    NONE,
    DESCEND,
    LEAD,
    SETTLE,
    REBALANCE,
  };

  bool cascadeBusy() const;
  void calibrateCascade(int direction);
  void startBottomFinish(double rightPosition, double leftPosition);
  void stepDescent(double position);
  void startRebalance(double rightPosition, double leftPosition);
  void endLoad(const char *reason, double rightPosition, double leftPosition);
  void updateLoadStage(double leftPosition, double rightPosition, double error);

  CascadeBottomStage cascadeBottomStage = CascadeBottomStage::NORMAL;
  int cascadeBottomCycles = 0;
  bool cascadeDownPressed = false;

  CascadeLoadStage cascadeLoadStage = CascadeLoadStage::NONE;
  int cascadeLoadCycles = 0;
  int cascadeLoadStallCycles = 0;
  bool cascadeLoadBottomDone = false;
  double cascadeLoadBalanceTarget = 0;

  int cascadeCalibrate = 0;
  bool cascadeCalibratePending = false;
  int cascadeCalibrateIdleCycles = 0;
  bool cascadeCalibrateBlocked = false;

  bool cascadeAtTop = false;
  int cascadeUpStallCycles = 0;
  int cascadeLogCounter = 0;

  pros::Motor cascadeLeft;
  pros::Motor cascadeRight;
  Intake intake;
  Piston clawPiston;
  Piston raisePiston;
};

} // namespace barc
