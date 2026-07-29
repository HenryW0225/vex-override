#include "barc/scoringMech.hpp"
#include "barc/log.hpp"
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
void ScoringMech::moveTwoBar(int velocity) { twoBarMotor.move_velocity(velocity); }
void ScoringMech::moveIntake(int velocity) { intakeMotor.move_velocity(velocity); }
void ScoringMech::moveClaw(int velocity) { clawMotor.move_velocity(velocity); }

void ScoringMech::setCascadeBrakeMode(pros::motor_brake_mode_e brakeMode) { cascadeMotor.set_brake_mode(brakeMode); }
void ScoringMech::setTwoBarBrakeMode(pros::motor_brake_mode_e brakeMode) { twoBarMotor.set_brake_mode(brakeMode); }
void ScoringMech::setIntakeBrakeMode(pros::motor_brake_mode_e brakeMode) { intakeMotor.set_brake_mode(brakeMode); }
void ScoringMech::setClawBrakeMode(pros::motor_brake_mode_e brakeMode) { clawMotor.set_brake_mode(brakeMode); }

void ScoringMech::toggleClaw() { clawPiston.toggle(); }

void ScoringMech::initialize() {
  cascadeMotor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  twoBarMotor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  intakeMotor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  clawMotor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  cascadeMotor.move_velocity(0);
  twoBarMotor.move_velocity(0);
  intakeMotor.move_velocity(0);
  clawMotor.move_velocity(0);

  cascadeRotation.reset_position();
  twoBarRotation.reset_position();
  clawRotation.reset_position();
}

void ScoringMech::calibration(pros::Controller &controller) {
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

  if (currentState == MANUAL) {
    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
      logMessage(DEBUG, "MOVING TO LOAD\n");
      currentState = MOVING_TO_LOAD;
      cascadeTargetPosition = 0;
      twoBarTargetAngle = 230;
      clawTargetAngle = 173;
    } else if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_Y)) {
      logMessage(DEBUG, "MOVING TO SCORE\n");
      toggleClaw();
      currentState = MOVING_TO_SCORE;
      cascadeTargetPosition = 720;
      twoBarTargetAngle = 130;
    }
  }

  int deltaCascade, deltaTwoBar, deltaClaw;
  if (currentState == MANUAL) {
    logMessage(DEBUG, "MANUAL MODE\n");

    if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
      moveCascade(600);
    } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
      moveCascade(-600);
    } else {
      moveCascade(0);
    }

    if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_X)) {
      moveTwoBar(600);
    } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_B)) {
      moveTwoBar(-600);
    } else {
      moveTwoBar(0);
    }

    if (twoBarRotation.get_angle() < 160) {
      logMessage(DEBUG, "Claw is following two bar\n");
      clawTargetAngle = 322 - (160 - twoBarRotation.get_angle() / 100);
      deltaClaw = clawTargetAngle - clawRotation.get_angle() / 100;
      float clawKp = -3;
      moveClaw(deltaClaw * clawKp);
    }
  } else {
    int deltaCascade, deltaTwoBar, deltaClaw;

    deltaCascade = cascadeTargetPosition - cascadeRotation.get_position() / 100;
    deltaTwoBar = twoBarTargetAngle - twoBarRotation.get_angle() / 100;

    if (currentState == MOVING_TO_LOAD) {
      deltaClaw = clawTargetAngle - clawRotation.get_angle() / 100;

      float twoBarKp = -1;
      float clawKp = -1;

      if (abs(deltaCascade) < 5) {
        moveCascade(0);
      } else {
        moveCascade(-400);
      }

      if (abs(deltaClaw) < 5) {
        moveClaw(0);
      } else {
        moveClaw(deltaClaw * clawKp);
      }
      moveTwoBar(-deltaTwoBar / abs(deltaTwoBar) * std::max(abs(deltaTwoBar), 50));

      if (abs(deltaCascade) < 5 && abs(deltaTwoBar) < 5 && abs(deltaClaw) < 5) {
        currentState = MANUAL;
        moveCascade(0);
        moveTwoBar(0);
        moveClaw(0);
      } else if (abs(deltaCascade) < 5 && abs(deltaTwoBar) < 5) {
        twoBarTargetAngle = 315;
      }
    } else {
      float cascadeKp = -1;
      float twoBarKp = 1;
      float clawKp = -1;

      moveCascade(deltaCascade * cascadeKp);
      moveTwoBar(deltaTwoBar * twoBarKp);

      if (twoBarRotation.get_angle() < 160) {
        clawTargetAngle = 322 - (160 - twoBarRotation.get_angle() / 100);
        deltaClaw = clawTargetAngle - clawRotation.get_angle() / 100;
        moveClaw(deltaClaw * clawKp);
      }

      if (abs(deltaCascade) < 5 && abs(deltaTwoBar) < 5 && abs(deltaClaw) < 5) {
        currentState = MANUAL;
        moveCascade(0);
        moveTwoBar(0);
        moveClaw(0);
      }
    }
  }
}