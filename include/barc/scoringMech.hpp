#pragma once

#include "barc/intake.hpp"
#include "barc/piston.hpp"
#include "pros/motors.hpp"
#include "pros/rotation.hpp"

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

  void toggleClaw();
  void toggleRaise();

  void moveCascadeTo(int position);
  void moveCascadeTo(int position, int maxRpm, int minRpm, double gain);
  void moveToLoad();

  int targetCascadeVelocity = 0;
  int targetCascadeVoltage = 0;
  int cascadeTargetPosition = 0;
  bool cascadeAuto = false;
  int cascadeAutoCycles = 0;
  int cascadeLoadStage = 0;
  int cascadeLoadStallCycles = 0;
  int cascadeMoveMax = 0;
  int cascadeMoveMin = 0;
  double cascadeMoveK = 0;

private:
  enum class CascadeBottomStage {
    NORMAL,
    BRAKING,
    TENSIONING,
  };

  CascadeBottomStage cascadeBottomStage = CascadeBottomStage::NORMAL;
  int cascadeBottomCycles = 0;
  bool cascadeDownPressed = false;

  pros::Motor cascadeLeft;
  pros::Motor cascadeRight;
  Intake intake;
  Piston clawPiston;
  Piston raisePiston;
};

} // namespace barc
