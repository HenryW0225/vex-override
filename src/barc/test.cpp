#include "barc/test.hpp"
#include "barc/log.hpp"
#include "barc/util.hpp"
#include "pros/misc.hpp"
#include "pros/motor_group.hpp"
#include "pros/motors.h"
#include "pros/motors.hpp"
#include "pros/rtos.hpp"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <vector>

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

// raw pod readings, so a sign can be checked without the odometry math in between
void barc::test::odomCheck(Odometry &odometry, TrackingWheel &vertical, TrackingWheel &horizontal,
                           pros::Controller &controller) {
  printf("ODOM_HEADER,vertical_in,horizontal_in,x_in,y_in,theta_deg\n");

  vertical.reset();
  horizontal.reset();
  odometry.setPose({0, 0, 0}, false);

  float verticalZero = vertical.getDistanceTraveled();
  float horizontalZero = horizontal.getDistanceTraveled();

  int line = 0;
  uint32_t last = pros::c::millis();
  while (true) {
    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
      verticalZero = vertical.getDistanceTraveled();
      horizontalZero = horizontal.getDistanceTraveled();
      odometry.setPose({0, 0, 0}, false);
    }

    const float verticalTravel = vertical.getDistanceTraveled() - verticalZero;
    const float horizontalTravel = horizontal.getDistanceTraveled() - horizontalZero;
    const Pose pose = odometry.getPose();

    printf("ODOM,%.2f,%.2f,%.2f,%.2f,%.2f\n", verticalTravel, horizontalTravel, pose.x, pose.y, pose.theta);

    if (line == 0) {
      controller.print(0, 0, "V%6.1f H%6.1f", verticalTravel, horizontalTravel);
    } else if (line == 1) {
      controller.print(1, 0, "X%6.1f Y%6.1f", pose.x, pose.y);
    } else {
      controller.print(2, 0, "T%6.1f A=zero ", pose.theta);
    }
    line = (line + 1) % 3;

    pros::c::task_delay_until(&last, 100);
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
  // one entry per angular PID band; trim to a single value to focus on one band
  const std::vector<int> bands = {15, 30, 45, 60, 120}; // Verify the remaining finish corrections.
  const int repeats = 2;
  const int settleMs = 1000;

  printf("TURN_HEADER,index,size_deg,target_deg,final_deg,error_deg,elapsed_ms\n");
  printf("TURN_SETTINGS,volt_max=80,volt_min=0,timeout_ms=3000\n");

  int index = 0;
  for (int size : bands) {
    for (int i = 0; i < repeats; i++) {
      // every turn starts from zero so its size, not its heading, selects the band,
      // and alternating the sign covers both directions
      const int target = (i % 2 == 0) ? size : -size;
      odometry.setPose({0, 0, 0}, false);

      const uint32_t start = pros::c::millis();
      float minTheta = 0, maxTheta = 0;
      int crossings = 0, lastSide = 0;
      std::atomic<bool> sampling{true}, sampleDone{false};
      pros::Task sampleTask([&] {
        uint32_t lastHeadingLog = 0;
        while (sampling.load()) {
          const float theta = odometry.getPose().theta;
          minTheta = std::min(minTheta, theta);
          maxTheta = std::max(maxTheta, theta);
          const float error = target - theta;
          const uint32_t sampleTime = pros::c::millis() - start;
          if (sampleTime - lastHeadingLog >= 100) {
            printf("TURN_SAMPLE,index=%d,t_ms=%u,theta=%.3f,error_deg=%.3f\n", index, sampleTime, theta, error);
            lastHeadingLog = sampleTime;
          }
          const int side = error > 0.3f ? 1 : error < -0.3f ? -1 : 0;
          if (side != 0) {
            if (lastSide != 0 && side != lastSide)
              ++crossings;
            lastSide = side;
          }
          pros::delay(10);
        }
        sampleDone.store(true);
      });
      chassis.turnToHeading(target, {.voltMax = 80,
                                    .direction = target > 0 ? AngularDirection::CW_CLOCKWISE
                                                            : AngularDirection::CCW_COUNTERCLOCKWISE})
          .waitUntilDone();
      const uint32_t elapsed = pros::c::millis() - start;

      pros::delay(settleMs);
      sampling.store(false);
      while (!sampleDone.load())
        pros::delay(1);

      const Pose pose = odometry.getPose();
      const float overshoot = std::max(0.0f, target > 0 ? maxTheta - target : target - minTheta);
      printf("TURN_DYNAMICS,index=%d,peak_overshoot_deg=%.3f,crossings=%d,min_theta=%.3f,max_theta=%.3f\n",
             index, overshoot, crossings, minTheta, maxTheta);
      printf("TURN_POSE,index=%d,x=%.3f,y=%.3f,theta=%.3f\n", index, pose.x, pose.y, pose.theta);
      printf("TURN,%d,%d,%d,%.2f,%.2f,%u\n", index++, size, target, pose.theta, angleError(target, pose.theta, false),
             elapsed);
    }
  }
}

void barc::test::driveDistance(Chassis &chassis, Odometry &odometry) {
  // one entry per lateral PID band; trim to a single value to focus on one band
  const std::vector<int> bands = {6, 24, 36, 48}; // Check both lateral PID bands, forward and backward.
  const int settleMs = 300;

  // dir: +1 forward then -1 back, so the robot drives x out and x back for each x and
  // ends near where it started. heading 0 means forward is +y, so travel is the change
  // in pose.y and pose.x is lateral drift. moveDistance picks direction from .forwards
  // (it takes |distance|), not the sign.
  printf("DIST_HEADER,index,size_in,dir,traveled_in,error_in,drift_in,elapsed_ms\n");
  printf("DIST_SETTINGS,volt_max=80,volt_min=0,angular_correction=1,heading_hold=1,steering=JAR,timeout_ms=2500\n");

  int index = 0;
  for (int size : bands) {
    odometry.setPose({0, 0, 0}, false);

    for (int dir = 1; dir >= -1; dir -= 2) {
      const Pose before = odometry.getPose();

      const uint32_t start = pros::c::millis();
      chassis.moveDistance(size, {.forwards = dir > 0, .voltMax = 80, .angularCorrection = true,
                                  .steering = SteeringMode::JAR, .timeout = 2500})
          .waitUntilDone();
      const uint32_t elapsed = pros::c::millis() - start;

      pros::delay(settleMs);

      const Pose after = odometry.getPose();
      const float traveled = after.y - before.y; // signed: +forward, -back
      printf("DIST,%d,%d,%d,%.2f,%.2f,%.2f,%u\n", index++, size, dir, traveled, dir * size - traveled, after.x,
             elapsed);
    }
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

// drive as normal; each new press of A prints the current pose to the terminal and controller
void barc::test::poseOnPress(Chassis &chassis, Odometry &odometry, pros::Controller &controller) {
  chassis.getOdometry().setPose({-48 - 7.4375f, 0 - 6.75f, 90}, false);
  chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
  uint32_t last = pros::c::millis();
  while (true) {
    chassis.arcade(controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y),
                   controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_X));

    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
      const Pose pose = odometry.getPose();
      printf("POSE,%.2f,%.2f,%.2f\n", pose.x, pose.y, pose.theta);
      controller.print(0, 0, "%.1f %.1f %.1f   ", pose.x, pose.y, pose.theta);
    }

    pros::c::task_delay_until(&last, 10);
  }
}
