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

void ScoringMech::toggleClaw() { clawPiston.toggle(); }

void ScoringMech::initialize() {
  cascadeMotor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  twoBarMotor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  intakeMotor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  clawMotor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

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
      logMessage(DEBUG, "Cascade: %d\n", cascadeRotation.get_angle() / 100);
      logMessage(DEBUG, "Two Bar: %d\n", twoBarRotation.get_angle() / 100);
      logMessage(DEBUG, "Claw: %d\n", clawRotation.get_angle() / 100);
      logMessage(DEBUG, "---------------------------\n");
    }
    pros::delay(10);
  }
}

void ScoringMech::opcontrol(pros::Controller &controller) {
  // manual control of cascade
  if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1) && currentState == MANUAL) {
    moveCascade(127);
  } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2) && currentState == MANUAL) {
    moveCascade(-127);
  } else if (currentState == MANUAL) {
    moveCascade(0);
  }

  // manual control of intake
  if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
    moveIntake(127);
  } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
    moveIntake(-127);
  } else {
    moveIntake(0);
  }

  // manual control of twobar
  if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_X) && currentState == MANUAL) {
    moveTwoBar(127);
  } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_B) && currentState == MANUAL) {
    moveTwoBar(-127);
  } else if (currentState == MANUAL) {
    moveTwoBar(0);
  }

  if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_A) && currentState == MANUAL) {
    currentState = MOVING_TO_LOAD;
    cascadeTargetPosition = 0;
    twoBarTargetAngle = 307;
    clawTargetAngle = 200;
  }

  if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_Y) && currentState == MANUAL) {
    toggleClaw();
    currentState = MOVING_TO_SCORE;
    cascadeTargetPosition = 720;
    twoBarTargetAngle = 140;
  }

  update();
}

float cascadeKp = -0.5;
float twoBarKp = -2;
float clawKp = -3;

void ScoringMech::update() {
  if (currentState != MOVING_TO_LOAD) {
    if (twoBarRotation.get_angle() / 100 < 189) {
      clawTargetAngle = 343 - (189 - twoBarRotation.get_angle() / 100);
    }
  }

  int deltaCascadePositions = cascadeRotation.get_position() / 100 - cascadeTargetPosition;
  int deltaTwoBarAngles = twoBarRotation.get_angle() / 100 - twoBarTargetAngle;
  int deltaClawAngles = clawRotation.get_angle() / 100 - clawTargetAngle;

  if (currentState == MOVING_TO_LOAD) {
    if (deltaCascadePositions < 3 && deltaTwoBarAngles < 3) {
      clawTargetAngle = 175;
    }

    if (deltaCascadePositions < 3 && deltaTwoBarAngles < 3 && deltaClawAngles < 3) {
      currentState = MANUAL;
    }
  } else if (currentState == MOVING_TO_SCORE) {
    if (abs(deltaCascadePositions) < 3 && abs(deltaTwoBarAngles) < 3) {
      currentState = MANUAL;
    }
  }

  moveClaw(deltaClawAngles * clawKp);

  if (currentState == MANUAL) {
    return;
  }

  moveCascade(deltaCascadePositions * cascadeKp);
  moveTwoBar(deltaTwoBarAngles * twoBarKp);
}