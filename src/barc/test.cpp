#include "barc/test.hpp"
#include "barc/log.hpp"
#include "pros/misc.hpp"
#include "pros/motors.h"
#include <cmath>

using namespace barc;

void barc::test::trackDistanceOverDefinedTime(Chassis &chassis, Odometry &odometry, int voltage, int ms) {
  printf("Time (ms),X (in),Y (in),Theta (deg),Distance (in)\n");

  uint32_t start = pros::c::millis();
  Pose startPose = odometry.getPose();

  chassis.setMovementsEnabled(false);
  chassis.move(voltage);

  uint32_t last = pros::c::millis();
  while ((last - start) <= ms) {
    Pose pose = odometry.getPose();

    printf("%d,%f,%f,%f,%f\n", last - start, pose.x, pose.y, pose.theta, pose.distance(startPose));

    pros::c::task_delay_until(&last, 10);
  }
}

void barc::test::trackDistanceDriverControl(Chassis &chassis, Odometry &odometry, pros::Controller &controller) {
  double sumOfDistance = 0;
  double oldX = 0, oldY = 0;
  bool isEnabled = false;

  while (true) {
    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_UP)) {
      Pose pose = odometry.getPose();
      double error = sqrt(pow(pose.x - 0, 2) + pow(pose.y - 0, 2));
      printf("%lf,(%lf %lf %lf),%lf,%lf%%\n", sumOfDistance, pose.x, pose.y, pose.theta, error,
             error / sumOfDistance * 100);

      odometry.setPose({0, 0, 0}, false);
      sumOfDistance = 0;
      oldX = 0;
      oldY = 0;

      isEnabled = !isEnabled;
    }

    if (!isEnabled) {
      pros::delay(20);
      continue;
    }

    Pose pose = odometry.getPose();
    double x = pose.x;
    double y = pose.y;

    sumOfDistance += sqrt(pow((x - oldX), 2) + pow((y - oldY), 2));

    oldX = x;
    oldY = y;

    int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
    int rightX = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);

    chassis.arcade(leftY, rightX);

    pros::delay(20);
  }
}

void barc::test::driveSquare(Chassis &chassis, Odometry &odometry, double squareWidth) {
  chassis.moveToPoint(0, squareWidth, {.voltMax = 70, .voltMin = 5, .exitRange = 0.5}).waitUntilDone();
  chassis.turnToPoint(squareWidth, squareWidth, {.voltMax = 70, .voltMin = 5, .exitRange = 0.5}).waitUntilDone();
  chassis.moveToPoint(squareWidth, squareWidth, {.voltMax = 70, .voltMin = 5, .exitRange = 0.5}).waitUntilDone();
  chassis.turnToPoint(squareWidth, 0, {.voltMax = 70, .voltMin = 5, .exitRange = 0.5}).waitUntilDone();
  chassis.moveToPoint(squareWidth, 0, {.voltMax = 70, .voltMin = 5, .exitRange = 0.5}).waitUntilDone();
  chassis.turnToPoint(0, 0, {.voltMax = 70, .voltMin = 5, .exitRange = 0.5}).waitUntilDone();
  chassis.moveToPoint(0, 0, {.voltMax = 70, .voltMin = 5, .exitRange = 0.5}).waitUntilDone();
  chassis.turnToHeading(0, {.voltMax = 70, .voltMin = 5, .exitRange = 0.5}).waitUntilDone();
  pros::delay(1000);
  printf("%lf, %lf, %lf\n", odometry.getPose().x, odometry.getPose().y, odometry.getPose().theta);
}

void barc::test::driveForward(Chassis &chassis, Odometry &odometry, double lengthOfMovement, int numOfTimes,
                              bool angularCorrection) {
  for (int i = 0; i < numOfTimes; i++) {
    chassis.moveDistance(lengthOfMovement, {.voltMin = 10, .exitRange = 1, .angularCorrection = angularCorrection})
        .waitUntilDone();
    chassis.move(0);
    pros::delay(1000);
    Pose pose = odometry.getPose();
    printf("%f, %f, %f\n", pose.x, pose.y, pose.theta);
  }
  chassis.turnToHeading(180).waitUntilDone();
}

void barc::test::turnToHeading(Chassis &chassis, Odometry &odometry) {
  std::vector<int> headings_90deg = {90, 180, 270, 0, 90, 180, 270};
  std::vector<int> headings_45deg = {45, 90, 135, 180, 225, 270, 315};
  std::vector<int> headings_60deg = {60, 120, 180, 240, 300, 0, 60};
  std::vector<int> headings_120deg = {120, 240, 0, 120, 240, 0, 120};
  std::vector<int> headings_15deg = {15, 30, 45, 60, 75, 90, 105};
  std::vector<int> headings_30deg = {30, 60, 90, 120, 150, 180, 210};
  std::vector<int> headings_180deg = {180, 0, 180, 0, 180, 0, 180};

  auto headings = headings_90deg; // set this to test a specific set of headings

  for (int heading : headings) {
    chassis.turnToHeading(heading, {}).waitUntilDone();
    pros::delay(1000);
    chassis.getOdometry().printPose();
    printf("\n\n");
  }
}

void barc::test::pistonTest(Piston &piston, pros::Controller &controller, int numberOfActuations, int breakInterval,
                            int delayTime) {
  for (int i = 1; i <= numberOfActuations; i++) {
    piston.toggle();
    pros::delay(delayTime);
    piston.toggle();
    controller.print(0, 0, "%d  ", i);
    pros::delay(delayTime);

    if (i % breakInterval == 0) {
      pros::delay(delayTime);
    }
  }
}

void barc::test::DanisTurnTest(Chassis &chassis, Inertial &imu) {
  chassis.setMovementsEnabled(true);
  chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
  imu.tare_rotation();

  double current;
  double cur_time = 0;
  uint32_t start_time = pros::c::millis();
  double start = imu.get_rotation();
  double previous = imu.get_rotation();
  chassis.arcade(0, 127);

  while (cur_time < 15000) {
    current = imu.get_rotation();

    if (floor((current - start) / 120.0) > floor((previous - start) / 120.0)) {
      logMessage(INFO, "Time to rotate 120 degrees: %d ms\n", pros::c::millis() - start_time);
      previous = current;
    }

    pros::delay(10);
    cur_time += 10;
  }
}

void barc::test::distanceResetTest(Chassis &chassis, Odometry &odometry, DistanceReset &distanceReset,
                                   pros::Controller &controller) {
  chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
  chassis.getOdometry().setPose({48, 48, 270}, false);

  while (true) {

    int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
    int leftX = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_X);

    chassis.arcade(leftY, leftX);

    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
      distanceReset.fullReset(chassis, chassis.getOdometry());
    }

    pros::delay(10);
  }
}