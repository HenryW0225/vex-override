#include "main.h"
#include "barc/chassis.hpp"
#include "barc/log.hpp"
#include "barc/test.hpp"
#include "config.hpp"
#include "pros/misc.h"
#include "pros/motors.h"
#include "pros/rtos.hpp"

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

  leftMotors.set_gearing({pros::MotorGears::blue, pros::MotorGears::blue, pros::MotorGears::green});
  rightMotors.set_gearing({pros::MotorGears::blue, pros::MotorGears::blue, pros::MotorGears::green});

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
void disabled() {
  logMessage(barc::INFO, "Disabled\n");
  chassis.move(0);
}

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

static const char *autonName(barc::AutonType type) {
  switch (type) {
  case LEFT_3PIN:
    return "Left 3 Pin";
  case RIGHT_3PIN_ELIM:
    return "Right 3 Pin Elim";
  case LEFT_4PIN:
    return "Left 4 Pin";
  case RIGHT_4PIN:
    return "Right 4 Pin";
  case SKILLS:
    return "Skills";
  case DRIVE_TEST:
    return "Drive Test";
  case MOTOR_TEST:
    return "Motor Test";
  case LEFT_SWP:
    return "Left SWP";
  case RIGHT_SWP:
    return "Right SWP";
  case RIGHT_3PIN_QUAL:
    return "Right 3 Pin Qual";
  }
  return "Unknown";
}

static void runAuton(barc::AutonType type) {
  switch (type) {
  case LEFT_3PIN:
    auton::left3Pin();
    break;
  case RIGHT_3PIN_ELIM:
    auton::right3PinElim();
    break;
  case LEFT_4PIN:
    auton::left4Pin();
    break;
  case RIGHT_4PIN:
    auton::right4Pin();
    break;
  case SKILLS:
    auton::skills();
    break;
  case DRIVE_TEST:
    auton::driveTest();
    break;
  case MOTOR_TEST:
    auton::motorTest();
    break;
  case LEFT_SWP:
    auton::leftSwp();
    break;
  case RIGHT_SWP:
    auton::rightSwp();
    break;
  case RIGHT_3PIN_QUAL:
    auton::right3PinQual();
    break;
  }
}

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
  /*
    constexpr float turnDegrees = 15;
    PID *turnPID = &angularPID_15.pid;

  chassis.getOdometry().setPose({0, 0, 0}, false);

  chassis
      .turnToHeading(turnDegrees, {.angularPID = turnPID})
      .waitUntilDone();

  const Pose finalPose = chassis.getOdometry().getPose();
  const float actualTurn = angleError(finalPose.theta, 0, false);

  controller.print(0, 0, "Turned:%6.1f  ", actualTurn);
  */
  logMessage(barc::INFO, "Autonomous\n");

  overallStopwatch.reset();

  logMessage(INFO, "Battery Level: %.0lf%%\n", pros::battery::get_capacity());
  logMessage(INFO, "Autonomous Type: %s%s\n", isMatchAuton(autonType) ? (color == RED ? "Red " : "Blue ") : "",
             autonName(autonType));

  chassis.setMovementsEnabled(true);
  chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);

  runAuton(autonType);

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

  logMessage(barc::INFO, "Driver control\n");

  chassis.setMovementsEnabled(false);
  chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);

  uint32_t last = pros::c::millis();
  uint32_t clawStallStartMs = 0;
  uint32_t lastClawBumpMs = 0;

  // test::trackDistanceDriverControl(chassis, chassis.getOdometry(), controller);

  while (true) {
    int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
    int leftX = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_X);

    chassis.sqrtArcade(leftY, leftX); // alex is sqrtArcade, vihaan is arcade

    if (!scoringMech.cascadeMacroActive) {
      if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
        scoringMech.moveCascadeUp();
      } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
        scoringMech.moveCascadeDown();
      } else {
        scoringMech.cascadeRest();
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_X)) { // alex is X, vihaan is L1
          scoringMech.moveActiveToggle(12000);
        } else {
          scoringMech.moveActiveToggle(0);
        }
      }
    }

    bool clawIn = controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1); // alex is L1, vihaan is A
    if (clawIn) {
      scoringMech.moveClaw(12000);
    } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
      scoringMech.moveClaw(-12000);
    } else {
      scoringMech.moveClaw(0);
    }
    // bump the cascade only after the claw stays bogged down for 100ms (grabbed a pin/cup), at most once per 3s
    const uint32_t now = pros::c::millis();
    if (clawIn && scoringMech.clawStalled()) {
      if (clawStallStartMs == 0)
        clawStallStartMs = now;
      if (now - clawStallStartMs >= 100 && now - lastClawBumpMs > 3000) {
        scoringMech.bumpCascadeUp(60);
        lastClawBumpMs = now;
      }
    } else {
      clawStallStartMs = 0;
    }

    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_Y)) {
      scoringMech.togglePassiveRoller();
    }

    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) {
      scoringMech.bumpCascadeUp(18);
    }

    pros::c::task_delay_until(&last, 10);
  }
}
