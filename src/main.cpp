#include "main.h"
#include "barc/chassis.hpp"
#include "barc/log.hpp"
#include "barc/scoringSettings.hpp"
#include "barc/test.hpp"
#include "config.hpp"
#include "pros/misc.h"
#include "pros/motors.h"
#include "pros/rtos.hpp"
#include <cmath>

Stopwatch overallStopwatch{"general"};

/**
 * Runs initialization code. This occurs as soon as the program is started.
 *
 * All other competition modes are blocked by initialize; it is recommended
 * to keep execution time for this mode under a few seconds.
 */

void initialize() {
  currentLevel = barc::DEBUG;

  // Draw the autonomous selector before any sensor initialization can block.
  lvgl_screen_init();

  logMessage(INFO, "Initialize\n");

  logMessage(INFO, "Program start.\n");

  imu.reset();
  while (imu.is_calibrating()) {
    pros::delay(50);
  }
  logMessage(INFO, "Inertial calibrated.\n");

  pros::delay(50);

  chassis.getOdometry().run();
  chassis.run();

  scoringMech.initialize();
}

/**
 * Runs while the robot is in the disabled state of Field Management System or
 * the VEX Competition Switch, following either autonomous or opcontrol. When
 * the robot is enabled, this task will exit.
 */
void disabled() { logMessage(barc::INFO, "Disabled\n"); }

/**
 * Runs after initialize(), and before autonomous when connected to the Field
 * Management System or the VEX Competition Switch. This is intended for
 * competition-specific initialization routines, such as an autonomous selector
 * on the LCD.
 *
 * This task will exit when the robot is enabled and autonomous or opcontrol
 * starts.
 */
void competition_initialize() { logMessage(barc::INFO, "Competition initialize\n"); }

/**
 * Runs the user autonomous code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the autonomous
 * mode. Alternatively, this function may be called in initialize or opcontrol
 * for non-competition testing purposes.
 *
 * If the robot is disabled or communications is lost, the autonomous task
 * will be stopped. Re-enabling the robot will restart the task, not re-start it
 * from where it left off.
 */
void autonomous() {
  logMessage(barc::INFO, "Autonomous\n");

  overallStopwatch.reset();

  logMessage(INFO, "Battery Level: %.0lf%%\n", pros::battery::get_capacity());
  if (autonType == LEFT_FAR_2PIN) {
    logMessage(INFO, "Autonomous Type: %s Left Far 2pin\n", color == RED ? "Red" : "Blue");
  } else if (autonType == LEFT_CLOSE_2PIN) {
    logMessage(INFO, "Autonomous Type: %s Left Close 2pin\n", color == RED ? "Red" : "Blue");
  } else if (autonType == LEFT_3PIN) {
    logMessage(INFO, "Autonomous Type: %s Left 3pin\n", color == RED ? "Red" : "Blue");
  } else if (autonType == RIGHT_FAR_2PIN) {
    logMessage(INFO, "Autonomous Type: %s Right Far 2pin\n", color == RED ? "Red" : "Blue");
  } else if (autonType == RIGHT_CLOSE_2PIN) {
    logMessage(INFO, "Autonomous Type: %s Right Close 2pin\n", color == RED ? "Red" : "Blue");
  } else if (autonType == RIGHT_3PIN) {
    logMessage(INFO, "Autonomous Type: %s Right 3pin\n", color == RED ? "Red" : "Blue");
  } else if (autonType == LEFT_ELIMS) {
    logMessage(INFO, "Autonomous Type: %s Left Elims\n", color == RED ? "Red" : "Blue");
  } else if (autonType == RIGHT_ELIMS) {
    logMessage(INFO, "Autonomous Type: %s Right Elims\n", color == RED ? "Red" : "Blue");
  } else if (autonType == SKILLS) {
    logMessage(INFO, "Autonomous Type: Skills\n");
  } else {
    logMessage(INFO, "Autonomous Type: Drive Test\n");
  }

  chassis.setMovementsEnabled(true);
  chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);

  scoringMech.startAutonControlTask();

  if (autonType == LEFT_FAR_2PIN) {
    auton::leftFar2pin();
  } else if (autonType == LEFT_CLOSE_2PIN) {
    auton::leftClose2pin();
  } else if (autonType == LEFT_3PIN) {
    auton::left3pin();
  } else if (autonType == RIGHT_FAR_2PIN) {
    auton::rightFar2pin();
  } else if (autonType == RIGHT_CLOSE_2PIN) {
    auton::rightClose2pin();
  } else if (autonType == RIGHT_3PIN) {
    auton::right3pin();
  } else if (autonType == LEFT_ELIMS) {
    auton::leftElimAlt();
  } else if (autonType == RIGHT_ELIMS) {
    auton::rightElims();
  } else if (autonType == SKILLS) {
    auton::skills();
  } else if (autonType == DRIVE_TEST) {
    auton::driveTest();
  }

  chassis.move(0);

  logMessage(INFO, "Autonomous Duration: %.3lf seconds.\n", (overallStopwatch.get() / 1000.0));
}

/**
 * Runs the operator control code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the operator
 * control mode.
 *
 * If no competition control is connected, this function will run immediately
 * following initialize().
 *
 * If the robot is disabled or communications is lost, the
 * operator control task will be stopped. Re-enabling the robot will restart the
 * task, not resume it from where it left off.
 */
void opcontrol() {
  if (distanceReset.resetTask != nullptr) {
    distanceReset.resetTask->remove();
    distanceReset.resetTask = nullptr;
  }

  if (scoringMech.autonControlTask != nullptr) {
    scoringMech.autonControlTask->remove();
    scoringMech.autonControlTask = nullptr;
  }

  logMessage(barc::INFO, "Driver control\n");

  chassis.setMovementsEnabled(false);
  chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);

  uint32_t last = pros::c::millis();

  // test::distanceResetTest(chassis, chassis.getOdometry(), distanceReset, controller);
  // scoringMech.callibrate(controller);

  while (true) {
    int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
    int leftX = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_X);

    chassis.arcade(leftY, leftX);

    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X)) {
      scoringMech.nextState();
    } else if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) {
      scoringMech.previousState();
    }

    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_Y)) {
      scoringMech.toggleClaw();
    }

    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
      scoringMech.fixClawMatchLoading();
    }

    // if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_LEFT)) {
    //   // Test the cup-safe LOAD -> LOW path using the left-auton scoring height.
    //   scoringMech.moveLoadToLowSafe(barc::ScoringSettings::LOW_CLAW_POSITION, 14000);
    // }

    // if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN)) {
    //   scoringMech.manualTwoBarDown();
    // } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_UP)) {
    //   scoringMech.manualTwoBarUp();
    // } else {
    //   scoringMech.stopManualTwoBar();
    // }

    scoringMech.update();

    if (!scoringMech.isUsingIntake()) {
      if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
        intake.forward(100);
      } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
        intake.reverse();
      } else {
        intake.stop();
      }
    }

    if (!scoringMech.isUsingCascade()) {
      if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
        scoringMech.manualCascadeUp();
      } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
        scoringMech.manualCascadeDown();
      } else {
        scoringMech.stopManualCascade();
      }
    }

    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT)) {
      logMessage(DEBUG, "Cascade: %d\n", scoringMech.getCascadePosition());
    }

    pros::c::task_delay_until(&last, 10);
  }
}
