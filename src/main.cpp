#include "main.h"
#include "barc/chassis.hpp"
#include "barc/log.hpp"
#include "barc/test.hpp"
#include "config.hpp"
#include "pros/misc.h"
#include "pros/motors.h"
#include "pros/rtos.hpp"

Stopwatch overallStopwatch{"general"};

#if SKILLS_V_BUILD
constexpr auto CLAW_BUTTON = pros::E_CONTROLLER_DIGITAL_A;
constexpr auto TILT_BUTTON = pros::E_CONTROLLER_DIGITAL_B;
constexpr auto LIFT_280_BUTTON = pros::E_CONTROLLER_DIGITAL_X;
#else
constexpr auto CLAW_BUTTON = pros::E_CONTROLLER_DIGITAL_Y;
constexpr auto TILT_BUTTON = pros::E_CONTROLLER_DIGITAL_X;
constexpr auto LIFT_280_BUTTON = pros::E_CONTROLLER_DIGITAL_B;
#endif

/**
 * Runs initialization code. This occurs as soon as the program is started.
 *
 * All other competition modes are blocked by initialize; it is recommended
 * to keep execution time for this mode under a few seconds.
 */

void initialize() {
  currentLevel = barc::TELEMETRY;

#if !CALIBRATION_BUILD && !ALIGNER_BUILD
  // Draw the autonomous selector before any sensor initialization can block.
  lvgl_screen_init();
#endif

  logMessage(INFO, "Initialize\n");

  logMessage(INFO, "Program start.\n");

#if CALIBRATION_BUILD
  logMessage(INFO, "PROGRAM_MODE,CALIBRATION\n");
#elif ALIGNER_BUILD
  logMessage(INFO, "PROGRAM_MODE,ALIGNER\n");
#elif SKILLS_V_BUILD
  logMessage(INFO, "PROGRAM_MODE,SKILLS-V\n");
#elif SKILLS_BUILD
  logMessage(INFO, "PROGRAM_MODE,SKILLS\n");
#else
  logMessage(INFO, "PROGRAM_MODE,COMPETITION\n");
#endif

  leftMotors.set_gearing({pros::MotorGears::blue, pros::MotorGears::blue, pros::MotorGears::green});
  rightMotors.set_gearing({pros::MotorGears::blue, pros::MotorGears::blue, pros::MotorGears::green});

#if CALIBRATION_BUILD
  logMessage(INFO, "Inertial calibration skipped in calibration mode.\n");
#else
  imu.reset();
  while (imu.is_calibrating()) {
    pros::delay(50);
  }
  logMessage(INFO, "Inertial calibrated.\n");
#endif

  pros::delay(50);

#if !CALIBRATION_BUILD
  chassis.getOdometry().run();
  chassis.run();
#endif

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
  scoringMech.stopCascadeTask();
  scoringMech.resetCascade();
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
  case RIGHT_3PIN:
    return "Right 3 Pin";
  case LEFT_4PIN:
    return "Left 4 Pin";
  case RIGHT_4PIN:
    return "Right 4 Pin";
  case SKILLS:
    return "Skills";
  case DRIVE_TEST:
    return "Drive Test";
  case LEFT_SWP:
    return "Left SWP";
  case RIGHT_SWP:
    return "Right SWP";
  }
  return "Unknown";
}

static void runAuton(barc::AutonType type) {
  switch (type) {
  case LEFT_3PIN:
    auton::left3Pin();
    break;
  case RIGHT_3PIN:
    auton::right3Pin();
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
  case LEFT_SWP:
    auton::leftSwp();
    break;
  case RIGHT_SWP:
    auton::rightSwp();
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
#if CALIBRATION_BUILD
  logMessage(barc::INFO, "Calibration build: autonomous disabled.\n");
  return;
#elif ALIGNER_BUILD
  logMessage(barc::INFO, "Aligner build: use controller X for left or A for right in opcontrol.\n");
  return;
#else
  logMessage(barc::INFO, "Autonomous\n");

  overallStopwatch.reset();

  logMessage(INFO, "Battery Level: %.0lf%%\n", pros::battery::get_capacity());
  logMessage(INFO, "Autonomous Type: %s%s\n", isMatchAuton(autonType) ? (color == RED ? "Red " : "Blue ") : "",
             autonName(autonType));

  chassis.setMovementsEnabled(true);
  chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
  // driver control leaves the mech in scoring configuration; the autons expect the boot one
  // scoringMech.setMode(barc::ScoringMech::Mode::ATTACK);
  scoringMech.startCascadeTask();

  runAuton(autonType);

  chassis.move(0);

  logMessage(INFO, "Autonomous Duration: %.3lf seconds.\n", (overallStopwatch.get() / 1000.0));
#endif
}

#if ALIGNER_BUILD
static void alignerControl() {
  // Use the same global field coordinate system as the match autons. The right
  // path is the left path mirrored across the field's x=y diagonal.
  const barc::Pose leftStartPose{-54.375f, -6.375f, 90.0f};
  const barc::Pose rightStartPose{-6.375f, -54.375f, 0.0f};
  const barc::Pose leftFinalPose{-60.0f, -13.75f, -47.0f};
  const barc::Pose rightFinalPose{-13.75f, -60.0f, 137.0f};
  constexpr float leftReverseDistance = -9.75f;
  constexpr float rightReverseDistance = -9.75f;

  chassis.setMovementsEnabled(true);
  chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
  controller.clear();
  pros::delay(100);

  const auto printAlignerInstructions = []() {
    controller.print(0, 0, "Place on seams");
    pros::delay(100);
    controller.print(1, 0, "Press Y for LEFT");
    pros::delay(100);
    controller.print(2, 0, "Press A for RIGHT");
  };

  // Always show the instructions, even if a selection button was held while
  // starting the slot.
  printAlignerInstructions();
  while (controller.get_digital(pros::E_CONTROLLER_DIGITAL_Y) ||
         controller.get_digital(pros::E_CONTROLLER_DIGITAL_A)) {
    pros::delay(10);
  }

  bool alignLeft = false;
  uint32_t lastInstructionRefresh = pros::millis();
  while (true) {
    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_Y)) {
      alignLeft = true;
      break;
    }
    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
      break;
    }
    if (pros::millis() - lastInstructionRefresh >= 1000) {
      printAlignerInstructions();
      lastInstructionRefresh = pros::millis();
    }
    pros::delay(10);
  }

  const barc::Pose startPose = alignLeft ? leftStartPose : rightStartPose;
  const barc::Pose finalPose = alignLeft ? leftFinalPose : rightFinalPose;
  const float reverseDistance = alignLeft ? leftReverseDistance : rightReverseDistance;
  const float firstHeading = alignLeft ? 0.0f : 90.0f;
  const auto turnDirection = alignLeft ? barc::AngularDirection::CCW_COUNTERCLOCKWISE
                                       : barc::AngularDirection::CW_CLOCKWISE;

  controller.clear();
  controller.print(0, 0, alignLeft ? "Aligning LEFT" : "Aligning RIGHT");
  chassis.getOdometry().setPose(startPose, false);
  overallStopwatch.reset();
  logMessage(INFO, "ALIGNER_SELECTED,side=%s,start_x=%.3f,start_y=%.3f,start_theta=%.3f\n",
             alignLeft ? "LEFT" : "RIGHT", startPose.x, startPose.y, startPose.theta);

  chassis
      .turnToHeading(firstHeading,
                     {.voltMax = 30,
                      .voltMin = 5,
                      .exitRange = 0.5f,
                      .direction = turnDirection,
                      .timeout = 1400})
      .waitUntilDone();
  chassis.moveDistance(reverseDistance,
                       {.forwards = false,
                        .voltMax = 28,
                        .voltMin = 5,
                        .exitRange = 0.25f,
                        .timeout = 1300})
      .waitUntilDone();
  chassis
      .turnToHeading(finalPose.theta,
                     {.voltMax = 28,
                      .voltMin = 5,
                      .exitRange = 0.5f,
                      .direction = turnDirection,
                      .timeout = 1200})
      .waitUntilDone();
  chassis.moveToPose(finalPose.x, finalPose.y, finalPose.theta,
                     {.voltMax = 35,
                      .voltMin = 18,
                      .exitRange = 0.2f,
                      .lead = 0.25f,
                      .timeout = 2500})
      .waitUntilDone();
  chassis.move(0);

  const barc::Pose pose = chassis.getOdometry().getPose();
  logMessage(INFO, "ALIGNER_DONE,t_ms=%u,x=%.3f,y=%.3f,theta=%.3f\n", overallStopwatch.get(), pose.x, pose.y,
             pose.theta);

  controller.clear();
  pros::delay(100);

  while (true) {
    controller.print(0, 0, "DONE X%.1f Y%.1f", pose.x, pose.y);
    pros::delay(100);
    controller.print(1, 0, "T %.1f", pose.theta);
    pros::delay(400);
  }
}
#endif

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
#if !CALIBRATION_BUILD
static void driverControl() {
  if (distanceReset.resetTask != nullptr) {
    distanceReset.resetTask->remove();
    distanceReset.resetTask = nullptr;
  }

  logMessage(barc::INFO, "Driver control\n");

  // the driver loop ticks the cascade itself, and an autonomous that ended mid-move would otherwise resume it
  scoringMech.stopCascadeTask();
  scoringMech.resetCascade();
  // start in scoring mode; the claw and cascade stay where autonomous left them, which is on a goal in a match
  scoringMech.setMode(barc::ScoringMech::Mode::SCORING);

  chassis.setMovementsEnabled(false);
  chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);

  uint32_t last = pros::c::millis();
  bool cascadeSkewWarningSent = false;
  bool clawButtonWasPressed = false;

  // test::distanceResetTest(chassis, chassis.getOdometry(), distanceReset, controller);
  // test::trackDistanceDriverControl(chassis, chassis.getOdometry(), controller);
  // test::poseOnPress(chassis, chassis.getOdometry(), controller);

  while (true) {
    int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
    int leftX = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_X);

    chassis.arcade(leftY, leftX);

    const bool cascadeUpPressed = controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1);
    if (cascadeUpPressed) {
      scoringMech.moveCascadeUp();
      if (!cascadeSkewWarningSent && scoringMech.cascadeSkewed()) {
        controller.rumble("---");
        cascadeSkewWarningSent = true;
      }
    } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
      scoringMech.moveCascadeDown();
    } else {
      scoringMech.stopCascade();
    }
    scoringMech.moveCascade();
    if (!cascadeUpPressed) {
      cascadeSkewWarningSent = false;
    }

#if !SKILLS_V_BUILD
    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
      scoringMech.moveToLoad();
    }
#endif
    const bool clawButtonPressed = controller.get_digital(CLAW_BUTTON);
    if (clawButtonPressed && !clawButtonWasPressed) {
      scoringMech.toggleClaw();
    } else if (!clawButtonPressed && clawButtonWasPressed) {
      scoringMech.releaseClawButton();
    }
    clawButtonWasPressed = clawButtonPressed;
    if (controller.get_digital_new_press(TILT_BUTTON)) {
      scoringMech.toggleRaise();
    }
    if (controller.get_digital_new_press(LIFT_280_BUTTON)) {
#if SKILLS_BUILD || SKILLS_V_BUILD
      scoringMech.setClaw(true);
      scoringMech.setRaise(true);
      scoringMech.moveCascadeTo(280);
#else
      scoringMech.switchMode();
#endif
    }
    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_DOWN)) {
      scoringMech.toggleRollers();
    }

    if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
      scoringMech.moveIntake(12000);
    } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
      scoringMech.moveIntake(-12000);
    } else {
      scoringMech.moveIntake(0);
    }

    pros::c::task_delay_until(&last, 10);
  }
}
#endif

void opcontrol() {
#if CALIBRATION_BUILD
  calibrationMode.run();
#elif ALIGNER_BUILD
  alignerControl();
#else
  driverControl();
#endif
}
