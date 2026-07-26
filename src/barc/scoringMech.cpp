#include "barc/scoringMech.hpp"
#include "barc/log.hpp"

using namespace barc;

// Scoring mechanism

ScoringMech::ScoringMech(pros::Motor &cascadeMotor, pros::Motor &twoBarMotor, pros::Motor &intakeMotor,
                         pros::Motor &clawMotor, pros::Rotation &cascadeRotation, pros::Rotation &twoBarRotation,
                         pros::Rotation &clawRotation, Piston &clawPiston)
    : cascadeMotor(cascadeMotor), twoBarMotor(twoBarMotor), intakeMotor(intakeMotor), clawMotor(clawMotor),
      cascadeRotation(cascadeRotation), twoBarRotation(twoBarRotation), clawRotation(clawRotation),
      clawPiston(clawPiston) {}

void ScoringMech::moveCascade(int voltage) { cascadeMotor.move(voltage); }
void ScoringMech::moveTwoBar(int voltage) { twoBarMotor.move(voltage); }
void ScoringMech::moveIntake(int voltage) { intakeMotor.move(voltage); }
void ScoringMech::moveClaw(int voltage) { clawMotor.move(voltage); }

void ScoringMech::setCascadeBrakeMode(pros::motor_brake_mode_e brakeMode) { cascadeMotor.set_brake_mode(brakeMode); }
void ScoringMech::setTwoBarBrakeMode(pros::motor_brake_mode_e brakeMode) { twoBarMotor.set_brake_mode(brakeMode); }
void ScoringMech::setIntakeBrakeMode(pros::motor_brake_mode_e brakeMode) { intakeMotor.set_brake_mode(brakeMode); }
void ScoringMech::setClawBrakeMode(pros::motor_brake_mode_e brakeMode) { clawMotor.set_brake_mode(brakeMode); }

void ScoringMech::initialize() {
  cascadeMotor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  twoBarMotor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  intakeMotor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  clawMotor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

  cascadeRotation.reset_position();
  twoBarRotation.reset_position();
  clawRotation.reset_position();
}

void ScoringMech::calibration() {
  cascadeMotor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  twoBarMotor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  intakeMotor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  clawMotor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);

  cascadeRotation.reset_position();
  twoBarRotation.reset_position();
  clawRotation.reset_position();

  logMessage(DEBUG, "Scoring Mech Calibration\n");
  logMessage(DEBUG, "---------------------------\n");

  while (true) {
    logMessage(DEBUG, "Cascade: %d\n", cascadeRotation.get_position());
    logMessage(DEBUG, "Two Bar: %d\n", twoBarRotation.get_position());
    logMessage(DEBUG, "Claw: %d\n", clawRotation.get_position());
    logMessage(DEBUG, "---------------------------\n");
    pros::delay(500);
  }
}

void ScoringMech::update() {
  // Check if the claw rotation should be following the two bar rotation
  if (twoBarRotation.get_position() < 1000) {
    clawPosition = 1000;
  }

  int twoBarDelta = twoBarRotation.get_position() - twoBarPosition;
  int clawDelta = clawRotation.get_position() - clawPosition;

  float twoBarKP = 0.5;
  float clawKP = 0.5;

  twoBarMotor.move(twoBarDelta * twoBarKP);
  clawMotor.move(clawDelta * clawKP);
}

void ScoringMech::setState(scoringMechTargetPosition position) {
  // Implementation for setting the state of the scoring mechanism

  if (position == LOADING_POSITION) {
    twoBarPosition = 10000;
    clawPosition = 10000;
  } else if (position == ABOUT_TO_SCORE) {
    twoBarPosition = 5000;
    clawPosition = 5000;
  } else if (position == VERTICAL_POSITION) {
    twoBarPosition = 0;
    clawPosition = 0;
  }
}
