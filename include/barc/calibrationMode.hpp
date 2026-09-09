#pragma once

#include "barc/buildConfig.hpp"

#if CALIBRATION_BUILD

#include "pros/misc.hpp"
#include "pros/motor_group.hpp"
#include "pros/motors.hpp"
#include <cstdint>

namespace barc {

class Chassis;
class ScoringMech;

class CalibrationMode {
public:
  CalibrationMode(pros::Controller &controller, Chassis &chassis, ScoringMech &scoringMech,
                  pros::MotorGroup &leftDrive, pros::MotorGroup &rightDrive, pros::Motor &cascadeLeft,
                  pros::Motor &cascadeRight);

  void run();

private:
  enum class SpoolStage {
    IDLE,
    MOVING,
    WAITING,
    TENSIONING,
  };

  void moveSpools(int direction);
  void stopSpools();
  void startSpoolTension();
  void cancelSpoolMovement();
  void zeroCascade();
  void runLiftCycle();

  void runDriveTest();
  void runIndividualDriveTest();

  void showIdleScreen();

  pros::Controller &controller;
  Chassis &chassis;
  ScoringMech &scoringMech;
  pros::MotorGroup &leftDrive;
  pros::MotorGroup &rightDrive;
  pros::Motor &cascadeLeft;
  pros::Motor &cascadeRight;

  SpoolStage spoolStage = SpoolStage::IDLE;
  int spoolDirection = 0;
  std::uint32_t spoolStageStart = 0;
  std::uint32_t lastSpoolLog = 0;
  bool tensionChordActive = false;
  bool lastTensionSuccessful = false;
  int leftResistanceCycles = 0;
  int rightResistanceCycles = 0;
  int liftCycleNumber = 0;

  bool resultsVisible = false;
  std::uint32_t lastScreenUpdate = 0;
};

} // namespace barc

#endif
