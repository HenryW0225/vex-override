#include "barc/scoringMech.hpp"
#include "barc/log.hpp"
#include <algorithm>
#include <cmath>
using namespace std;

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

void ScoringMech::openClaw() { clawPiston.setValue(Piston::OPEN); }
void ScoringMech::closeClaw() { clawPiston.setValue(Piston::CLOSED); }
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

  if (manual) {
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

    if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_Y)) {
      if (clawPiston.getValue()) {
        manual = false;
        currentState = CLAMP;
      } else {
        openClaw();
        autoCascade = true;
        cascadeTargetPosition = cascadeRotation.get_position() + 150;
      }
    }

    if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_A)) {
      manual = false;
      if (currentState == CLAMP or currentState == SCORE) {
        currentState = LOAD;
      } else {
        currentState = SCORE;
      }
    }

    clawFollowTwoBar();
  } else {
    runStateMachine();
  }

  autoUpdate()
}

void ScoringMech::updateStateMachine() {
  if (currentState == LOAD) {
    autoCascade = true;
    autoTwoBar = true;
    autoClaw = true;

    cascadeKP = 1;
    twoBarKP = 1;
    clawKP = 1;

  } else if (currentState == SCORE) {
    autoCascade = true;
    autoTwoBar = true;

    cascadeKP = 1;
    twoBarKP = 1;
  } else if (currentState == CLAMP) {
    autoClaw = true;

    clawKP = 1;

    clawTargetAngle = 16800;
  }
}

void ScoringMech::runStateMachine() {
  if (autoCascade) {
    int deltaCascade = cascadeTargetPosition - cascadeRotation.get_position();

    if (abs(deltaCascade) < cascadeExitRange) {
      moveCascade(0);
      autoCascade = false;
    } else {
      float cascadeSpeed = deltaCascade * cascadeKP;

      cascadeSpeed = max(cascadeMinSpeed, abs((int)cascadeSpeed));
      cascadeSpeed = deltaCascade > 0 ? cascadeSpeed : -cascadeSpeed;

      moveCascade(cascadeSpeed);
    }
  }

  if (autoTwoBar) {
    int deltaTwoBar = twoBarTargetAngle - twoBarRotation.get_angle();

    if (abs(deltaTwoBar) < twoBarExitRange) {
      moveTwoBar(0);
      autoTwoBar = false;
    } else {
      float twoBarSpeed = deltaTwoBar * twoBarKP;

      twoBarSpeed = max(twoBarMinSpeed, abs((int)twoBarSpeed));
      twoBarSpeed = deltaTwoBar > 0 ? twoBarSpeed : -twoBarSpeed;

      moveTwoBar(twoBarSpeed);
    }
  }

  if (autoClaw) {
    int deltaClaw = clawTargetAngle - clawRotation.get_angle();

    if (abs(deltaClaw) < clawExitRange) {
      moveClaw(0);
      autoClaw = false;
    } else {
      float clawSpeed = deltaClaw * clawKP;

      clawSpeed = max(clawMinSpeed, abs((int)clawSpeed));
      clawSpeed = deltaClaw > 0 ? clawSpeed : -clawSpeed;

      moveClaw(clawSpeed);
    }
  }
}

void ScoringMech::clawFollowTwoBar() {
  if (twoBarRotation.get_angle() < 16000) {
    float clawKP = 1;

    int targetClawAngle = 0;

    int clawExitRange = 100;

    int clawMinSpeed = 50;

    int deltaClaw = targetClawAngle - clawRotation.get_angle();
  }
}
