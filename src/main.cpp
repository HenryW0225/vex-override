#include "main.h"
#include "barc/chassis.hpp"
#include "barc/log.hpp"
#include "barc/scorer.hpp"
#include "config.hpp"
#include "pros/misc.h"
#include "pros/rtos.hpp"
#include <map>

Stopwatch overallStopwatch{"general"};

/**
 * Runs initialization code. This occurs as soon as the program is started.
 *
 * All other competition modes are blocked by initialize; it is recommended
 * to keep execution time for this mode under a few seconds.
 */
void initialize() {
  currentLevel = barc::DEBUG;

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
  scorer.runTask();

  scorer.setArmTargetGoal(MIDDLE_GOAL);

  lvgl_screen_init();

  ai_sensor.enable_detection_types(pros::AivisionModeType::tags);
  ai_sensor.set_tag_family(pros::AivisionTagFamily::tag_21H7);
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

  print_to_controller = false;

  overallStopwatch.reset();

  logMessage(INFO, "Battery Level: %.0lf%%\n", pros::battery::get_capacity());
  if (autonType == SKILLS) {
    logMessage(INFO, "Autonomous Type: Skills\n");
  } else {
    // create an auton type to auton type string mapping for logging purposes
    std::map<barc::AutonType, std::string> autonTypeMap = {
        {barc::PLACEHOLDER_1, "Placeholder 1"},
        {barc::PLACEHOLDER_2, "Placeholder 2"},
        {barc::PLACEHOLDER_3, "Placeholder 3"},
        {barc::PLACEHOLDER_4, "Placeholder 4"},
        {barc::PLACEHOLDER_5, "Placeholder 5"},
        {barc::PLACEHOLDER_6, "Placeholder 6"},
        {barc::PLACEHOLDER_7, "Placeholder 7"},
        {barc::PLACEHOLDER_8, "Placeholder 8"},
        {barc::SKILLS, "Skills"},
    };

    logMessage(INFO, "Autonomous Type: %s %s\n", ((side == LEFT) ? "Left" : "Right"),
               autonTypeMap.count(autonType) ? autonTypeMap[autonType].c_str() : "Unknown");
  }

  chassis.setMovementsEnabled(true);
  chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);

  if (autonType == PLACEHOLDER_1) {
    auton::placeholder_1();
  } else if (autonType == PLACEHOLDER_2) {
    auton::placeholder_2();
  } else if (autonType == PLACEHOLDER_3) {
    auton::placeholder_3();
  } else if (autonType == PLACEHOLDER_4) {
    auton::placeholder_4();
  } else if (autonType == PLACEHOLDER_5) {
    auton::placeholder_5();
  } else if (autonType == PLACEHOLDER_6) {
    auton::placeholder_6();
  } else if (autonType == PLACEHOLDER_7) {
    auton::placeholder_7();
  } else if (autonType == PLACEHOLDER_8) {
    auton::placeholder_8();
  } else if (autonType == SKILLS) {
    auton::skills();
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
  logMessage(barc::INFO, "Driver control\n");

  // autonomous();
  // pros::delay(100000);

  print_to_controller = false;

  chassis.setMovementsEnabled(false);
  chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);

  uint32_t last = pros::c::millis();
  while (true) {
    int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
    int leftX = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_X);

    chassis.arcade(leftY, leftX);

    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L1)) {
      printf("Aligning with tag...\n");
      printf("Object count: %d\n", ai_sensor.get_object_count());
      bool alligned = false;
      while (!alligned) {
        auto objects = ai_sensor.get_all_objects();
        for (const auto &object : objects) {
          if (object.type != pros::E_AIVISION_DETECTED_TAG) {
            continue;
          }
          printf("detected\n");
          int tagCenterX =
              (object.object.tag.x0 + object.object.tag.x1 + object.object.tag.x2 + object.object.tag.x3) / 4 - 160;
          printf("Tag detected with x offset: %d\n", tagCenterX);
          float speed = (tagCenterX) / 160.0 * 40;
          chassis.arcade(0, speed);
          if (abs(tagCenterX) < 10) {
            alligned = true;
            break;
          }
        }
        pros::delay(10);
      }
    }

    pros::c::task_delay_until(&last, 10);
  }
}