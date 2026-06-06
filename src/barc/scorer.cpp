#include "barc/scorer.hpp"
#include "api.hpp"
#include "config.hpp"
#include "log.hpp"
#include "pros/adi.hpp"
#include "pros/motors.h"

using namespace barc;

std::vector<float> armTargetPositions = {
    0,   // DOWN
    4,   // ABOVE_DOWN
    70,  // HALF_LONG
    35,  // HALF_MIDDLE
    140, // LONG
    145, // MIDDLE
    30   // DISENGAGE_PTO
};

Scorer::Scorer(pros::Motor &motor, pros::Rotation &rotation, barc::Piston &pto)
    : motor(motor), rotation(rotation), pto(pto) {
  motor.set_brake_mode_all(pros::E_MOTOR_BRAKE_BRAKE);

  rotation.set_data_rate(10);
  rotation.set_position(0);
}

/*
ARM CONTROL
*/

void Scorer::moveArmToPosition() {
  if (!armAutomaticControlEnabled)
    return;

  double actualRotation = getArmActualRotation();

  if (ptoEnabled) {
    // step 1: check if arm should come back down
    if (!armPositionHoldEnabled) {
      if (armTargetPosition != DOWN) {
        if (armTargetGoal == LONG_GOAL) {
          if (armHalfScoreEnabled && actualRotation > armTargetPositions[HALF_LONG] - 3) {
            logMessage(DEBUG, "Arm reached half long position, bringing down\n");
            setArmTargetPosition(DOWN);
          } else if (!armHalfScoreEnabled && actualRotation > armTargetPositions[LONG] - 3) {
            logMessage(DEBUG, "Arm reached long position, bringing down\n");
            setArmTargetPosition(DOWN);
          }
        } else if (armTargetGoal == MIDDLE_GOAL) {
          if (armHalfScoreEnabled && actualRotation > armTargetPositions[HALF_MIDDLE] - 3) {
            logMessage(DEBUG, "Arm reached half middle position, bringing down\n");
            setArmTargetPosition(DOWN);
          } else if (!armHalfScoreEnabled && actualRotation > armTargetPositions[MIDDLE] - 3) {
            logMessage(DEBUG, "Arm reached middle position, bringing down\n");
            setArmTargetPosition(DOWN);
          }
        }
      }
    }

    // step 2: shut off pto if arm is fully down

    if (armTargetPosition == DOWN && actualRotation < armTargetPositions[DISENGAGE_PTO]) {
      logMessage(DEBUG, "Arm has reached down position, PTO off: %lf, time: %lf\n", actualRotation,
                 overallStopwatch.get() / 1000.0);
      setPTOEnabled(false);
      setIntakeDirection(OFF);
    }
  }

  // step 3: bring hood up if arm is moving to score

  if (!hoodOverrideEnabled) {
    if (armTargetPosition != DOWN || actualRotation > armTargetPositions[ABOVE_DOWN]) {
      // logMessage(DEBUG, "Hood turned on: %lfdeg, pos %d\n", actualRotation, armTargetPosition);
      hoodPiston.setValue(true);
    } else {
      // logMessage(DEBUG, "Hood turned off: %lfdeg, pos %d\n", actualRotation, armTargetPosition);
      hoodPiston.setValue(false);
    }
  }

  // step 4: physically move arm to target position

  if (ptoEnabled) {
    double currentPosition = rotation.get_position() / 100.0;
    double aimedPosition = armTargetPositions[armTargetPosition];

    double speed = scorerVoltage;
    double diff = currentPosition - aimedPosition;

    if (armTargetPosition == DOWN) {
      double diffToStartPLoop = 70.0;
      int maxVoltage = 127;
      speed = -((diff / diffToStartPLoop) * maxVoltage); // P loop
    }

    double exitRange = 1;
    if (std::abs(diff) < exitRange || (armTargetPosition == DOWN && currentPosition < armTargetPositions[DOWN])) {
      moveArmWithVoltage(0);
    } else {
      moveArmWithVoltage(speed);
    }
  }
}

void Scorer::moveIntake() {
  if (ptoEnabled)
    return;

  if (!hoodOverrideEnabled) {
    hoodPiston.setValue(false);
  }

  if (intakeDirection == INTAKE) {
    moveArmWithVoltage(intakeVoltage);
  } else if (intakeDirection == OUTTAKE) {
    moveArmWithVoltage(-intakeVoltage);
  } else {
    moveArmWithVoltage(0);
  }
}

void Scorer::moveArmWithVoltage(int voltage) { motor.move(voltage); }

void Scorer::score() {
  if (armTargetGoal == LONG_GOAL)
    score(127);
  else
    score(60);
}

void Scorer::score(int armVoltage) {
  scorer.setPTOEnabled(true);
  if (armTargetGoal == LONG_GOAL) {
    setArmTargetPosition(armHalfScoreEnabled ? HALF_LONG : LONG);
    setScorerVoltage(armVoltage);
  } else if (armTargetGoal == MIDDLE_GOAL) {
    setArmTargetPosition(armHalfScoreEnabled ? HALF_MIDDLE : MIDDLE);
    setScorerVoltage(armVoltage);
  }
}

/*
CONFIGURATION
*/

void Scorer::setArmTargetPosition(ArmTargetPosition armTargetPosition) {
  logMessage(TRACE, "%d, %d, %f, %f\n", this->armTargetPosition, armTargetPosition,
             armTargetPositions[armTargetPosition], armTargetPositions[this->armTargetPosition]);

  this->armTargetPosition = armTargetPosition;
}

ArmTargetPosition Scorer::getArmTargetPosition() { return armTargetPosition; }

double Scorer::getArmActualRotation() { return rotation.get_position() / 100.0; }

void Scorer::setArmTargetGoal(ArmTargetGoal armTargetGoal) {
  this->armTargetGoal = armTargetGoal;

  if (armTargetGoal == LONG_GOAL) {
    scoringPiston.setValue(true);
  } else if (armTargetGoal == MIDDLE_GOAL) {
    scoringPiston.setValue(false);
  }

  logMessage(DEBUG, "Set arm target goal to %d\n", armTargetGoal);
}

ArmTargetGoal Scorer::getArmTargetGoal() { return armTargetGoal; }

void Scorer::setArmHalfScoreEnabled(bool armHalfScoreEnabled) { this->armHalfScoreEnabled = armHalfScoreEnabled; }

bool Scorer::getArmHalfScoreEnabled() { return armHalfScoreEnabled; }

void Scorer::setArmAutomaticControlEnabled(bool armAutomaticControlEnabled) {
  this->armAutomaticControlEnabled = armAutomaticControlEnabled;
}

bool Scorer::getArmAutomaticControlEnabled() { return armAutomaticControlEnabled; }

void Scorer::setIntakeDirection(IntakeDirection intakeDirection) {
  setPTOEnabled(false);
  this->intakeDirection = intakeDirection;
}

IntakeDirection Scorer::getIntakeDirection() { return this->intakeDirection; }

void Scorer::setScorerVoltage(int scorerVoltage) { this->scorerVoltage = scorerVoltage; }

int Scorer::getScorerVoltage() { return scorerVoltage; }

void Scorer::setIntakeVoltage(int intakeVoltage) { this->intakeVoltage = intakeVoltage; }

int Scorer::getIntakeVoltage() { return intakeVoltage; }

void Scorer::setPTOEnabled(bool ptoEnabled) {
  pto.setValue(ptoEnabled);
  this->ptoEnabled = ptoEnabled;
}

bool Scorer::getPTOEnabled() { return ptoEnabled; }

/*
OVERRIDES
*/

void Scorer::setHoodOverrideEnabled(bool hoodOverrideEnabled) { this->hoodOverrideEnabled = hoodOverrideEnabled; }

bool Scorer::getHoodOverrideEnabled() { return hoodOverrideEnabled; }

void Scorer::setArmPositionHoldEnabled(bool armPositionHoldEnabled) {
  this->armPositionHoldEnabled = armPositionHoldEnabled;
}

bool Scorer::getArmPositionHoldEnabled() { return armPositionHoldEnabled; }

/*
TASK
*/

void Scorer::setTaskEnabled(bool taskEnabled) { this->taskEnabled = taskEnabled; }

bool Scorer::getTaskEnabled() { return taskEnabled; }

void Scorer::runTask() {
  if (task == nullptr) {
    task = new pros::Task{[&] {
      uint32_t last = pros::c::millis();
      while (true) {
        if (taskEnabled) {
          if (!ptoEnabled) {
            moveIntake();
          } else {
            moveArmToPosition();
          }
        }

        pros::c::task_delay_until(&last, 10);
      }
    }};
  }
}