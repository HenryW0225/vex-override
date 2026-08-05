#include "autons.h"
#include "barc/log.hpp"
#include "barc/scoringSettings.hpp"
#include "config.hpp"

namespace {

constexpr int TOGGLE_VOLTAGE = 90;
constexpr int TOGGLE_MOVE_BACK_TIME = 300;
constexpr int TOGGLE_MOVE_FWD_TIME = 150;
constexpr int TOGGLE_STOP_TIME = 75;
constexpr int WALL_SETTLE_TIME = 150;
constexpr float WALL_CLEAR_DISTANCE = 6;

} // namespace

void auton::skills() {
  // Exact Red Left qualification starting position.
  chassis.getOdometry().setPose({-60, -12, 115}, false);

  // Flip the Toggle and square against the wall.
  leftMotors.move(-TOGGLE_VOLTAGE);
  pros::delay(TOGGLE_MOVE_BACK_TIME);

  leftMotors.move(0);
  pros::delay(TOGGLE_STOP_TIME);

  leftMotors.move(TOGGLE_VOLTAGE);
  pros::delay(TOGGLE_MOVE_FWD_TIME);

  leftMotors.move(-TOGGLE_VOLTAGE);
  pros::delay(TOGGLE_MOVE_BACK_TIME);

  leftMotors.move(0);
  pros::delay(WALL_SETTLE_TIME);

  // Wall contact gives the Robot a known heading.
  const barc::Pose pose = chassis.getOdometry().getPose();
  chassis.getOdometry().setPose({pose.x, pose.y, 90}, false);
  pros::delay(100);

  // Move away from the wall for the distance sensors.
  chassis
      .moveDistance(
          WALL_CLEAR_DISTANCE,
          {.voltMax = 60, .exitRange = 0.25, .timeout = 1500})
      .waitUntilDone();

  chassis.stop();
  pros::delay(WALL_SETTLE_TIME);

  scoringMech.moveLoadToLow(0, 7500);

  distanceReset.fullReset(chassis, chassis.getOdometry());
  pros::delay(100);
  distanceReset.fullReset(chassis, chassis.getOdometry());
  pros::delay(100);

  // Score the Preload.
  chassis
      .moveToPoint(
          -24 + chassis.getOdometry().getPose().y,
          chassis.getOdometry().getPose().y,
          {.voltMax = 80, .exitRange = 0.25, .timeout = 1000})
      .waitUntilDone();

  chassis
      .turnToPoint(
          -24,
          0,
          {.voltMax = 80,
           .voltMin = 10,
           .exitRange = 0.25,
           .timeout = 1250})
      .waitUntilDone();

  chassis
      .moveDistance(
          -10.5,
          {.forwards = false,
           .voltMax = 80,
           .exitRange = 0.25,
           .timeout = 1000})
      .waitUntilDone();

  while (scoringMech.currentPhase != barc::ScoringPhase::IDLE &&
         scoringMech.currentPhase != barc::ScoringPhase::FAULT) {
    pros::delay(10);
  }

  if (scoringMech.currentPhase == barc::ScoringPhase::FAULT) {
    return;
  }

  scoringMech.toggleClaw();
  pros::delay(150);

  /*
   * Pick up the first nearby yellow Pin and score it on the
   * same red Goal.
   */
  chassis.moveToPoint(
      -32,
      -12,
      {.voltMax = 80, .exitRange = 0.25, .timeout = 800});

  scoringMech.moveClawToPosition(-2750);
  scoringMech.moveCascadeToPosition(0);
  chassis.waitUntilDone();

  chassis
      .turnToPoint(
          -46,
          0,
          {.voltMax = 70,
           .voltMin = 10,
           .exitRange = 1,
           .timeout = 800})
      .waitUntilDone();

  chassis
      .moveToPoint(
          -27.8,
          -17.1,
          {.forwards = false,
           .voltMax = 80,
           .exitRange = 0.25,
           .timeout = 800})
      .waitUntilDone();

  scoringMech.moveClawToPosition(-2000);
  pros::delay(150);
  scoringMech.toggleClaw();

  while (scoringMech.currentPhase ==
         barc::ScoringPhase::LOW_CLAW_CLOSE) {
    pros::delay(10);
  }

  if (scoringMech.currentPhase == barc::ScoringPhase::FAULT) {
    return;
  }

  pros::delay(100);
  scoringMech.moveCascadeToPosition(50000);
  pros::delay(700);

  chassis
      .turnToPoint(
          24,
          6,
          {.voltMax = 80,
           .voltMin = 10,
           .exitRange = 1,
           .timeout = 800})
      .waitUntilDone();

  chassis
      .moveToPoint(
          -41,
          -19.3,
          {.forwards = false,
           .voltMax = 80,
           .exitRange = 0.25,
           .timeout = 1000})
      .waitUntilDone();

  scoringMech.moveCascadeToPosition(41000);
  scoringMech.moveClawToPosition(-2000);
  pros::delay(700);

  scoringMech.toggleClaw();
  pros::delay(350);

  chassis
      .moveDistance(
          4,
          {.voltMax = 80, .exitRange = 0.25, .timeout = 1000})
      .waitUntilDone();

  /*
   * Pick up the second nearby yellow Pin and score it on the
   * same red Goal.
   */
  chassis
      .turnToHeading(
          90,
          {.voltMax = 80,
           .voltMin = 0.25,
           .exitRange = 1,
           .timeout = 800})
      .waitUntilDone();

  distanceReset.fullReset(chassis, chassis.getOdometry());
  pros::delay(100);
  distanceReset.fullReset(chassis, chassis.getOdometry());
  pros::delay(100);

  chassis.moveDistance(
      7,
      {.voltMax = 80, .exitRange = 0.25, .timeout = 1000});

  scoringMech.moveCascadeToPosition(200);
  scoringMech.moveClawToPosition(-2800);
  chassis.waitUntilDone();

  chassis
      .turnToPoint(
          -48,
          -48,
          {.forwards = false,
           .voltMax = 80,
           .voltMin = 10,
           .exitRange = 1,
           .timeout = 800})
      .waitUntilDone();

  chassis
      .moveToPoint(
          -41.1,
          -39.3,
          {.forwards = false,
           .voltMax = 80,
           .exitRange = 0.25,
           .timeout = 900})
      .waitUntilDone();

  // Use the same pickup mechanism sequence as the first yellow Pin.
  scoringMech.moveClawToPosition(-2000);
  pros::delay(150);
  scoringMech.toggleClaw();

  while (scoringMech.currentPhase ==
         barc::ScoringPhase::LOW_CLAW_CLOSE) {
    pros::delay(10);
  }

  if (scoringMech.currentPhase == barc::ScoringPhase::FAULT) {
    return;
  }

  pros::delay(200);

  chassis.turnToPoint(
      -46,
      -24,
      {.forwards = false,
       .voltMax = 80,
       .voltMin = 10,
       .exitRange = 1,
       .timeout = 800});

  // Higher mechanism position for the taller stack.
  scoringMech.moveTwoBarAndClawToPosition(-16000, 11000);
  chassis.waitUntilDone();

  chassis
      .moveToPoint(
          -43,
          -32,
          {.forwards = false,
           .voltMax = 80,
           .exitRange = 0.25,
           .timeout = 1000})
      .waitUntilDone();

  pros::delay(150);
  scoringMech.toggleClaw();

  /*
   * OPTIONAL MIDFIELD ADDITION — CURRENTLY COMMENTED OUT
   *
   * Pick up the red/blue Pin near (-24, 0), score it directly
   * on the empty tall Midfield Goal, then remain in Midfield.
   *
   * The tall-Goal scoring height and final approach position
   * must be tested and tuned on the real Robot.
   *
   * pros::delay(200);
   *
   * // Clear the completed red Goal stack.
   * chassis
   *     .moveDistance(
   *         4,
   *         {.voltMax = 80,
   *          .exitRange = 0.25,
   *          .timeout = 800})
   *     .waitUntilDone();
   *
   * // Lower the mechanism for the red/blue Pin pickup.
   * chassis.moveToPoint(
   *     -36,
   *     -12,
   *     {.voltMax = 80,
   *      .exitRange = 0.5,
   *      .timeout = 1200});
   *
   * scoringMech.moveCascadeToPosition(200);
   * scoringMech.moveTwoBarAndClawToPosition(-29500, -2800);
   * chassis.waitUntilDone();
   *
   * // Point the rear claw toward the Pin at (-24, 0).
   * chassis
   *     .turnToPoint(
   *         -24,
   *         0,
   *         {.forwards = false,
   *          .voltMax = 80,
   *          .voltMin = 10,
   *          .exitRange = 1,
   *          .timeout = 1000})
   *     .waitUntilDone();
   *
   * // Stop with the rear claw approximately seven inches
   * // from the Pin's field coordinate.
   * chassis
   *     .moveToPoint(
   *         -31,
   *         -7,
   *         {.forwards = false,
   *          .voltMax = 70,
   *          .exitRange = 0.25,
   *          .timeout = 1200})
   *     .waitUntilDone();
   *
   * // Grab the red/blue Pin with the low pickup sequence.
   * scoringMech.moveClawToPosition(-2000);
   * pros::delay(150);
   * scoringMech.toggleClaw();
   *
   * while (scoringMech.currentPhase ==
   *        barc::ScoringPhase::LOW_CLAW_CLOSE) {
   *   pros::delay(10);
   * }
   *
   * if (scoringMech.currentPhase ==
   *     barc::ScoringPhase::FAULT) {
   *   return;
   * }
   *
   * pros::delay(200);
   *
   * // Turn the rear scoring mechanism toward the tall
   * // Midfield Goal at (0, 0).
   * chassis.turnToPoint(
   *     0,
   *     0,
   *     {.forwards = false,
   *      .voltMax = 80,
   *      .voltMin = 10,
   *      .exitRange = 1,
   *      .timeout = 1000});
   *
   * // Initial untested tall-Goal scoring position.
   * scoringMech.moveCascadeToPosition(50000);
   * scoringMech.moveTwoBarAndClawToPosition(-16000, 11000);
   * chassis.waitUntilDone();
   *
   * // Approach the Midfield Goal from its left side.
   * chassis
   *     .moveToPoint(
   *         -10,
   *         0,
   *         {.forwards = false,
   *          .voltMax = 70,
   *          .exitRange = 0.25,
   *          .timeout = 1400})
   *     .waitUntilDone();
   *
   * pros::delay(150);
   * scoringMech.toggleClaw();
   * pros::delay(250);
   *
   * // Move away from the scored Pin so it is not touching
   * // the Robot at the end of the Match. The Robot should
   * // remain inside the Midfield.
   * chassis
   *     .moveDistance(
   *         4,
   *         {.voltMax = 60,
   *          .exitRange = 0.25,
   *          .timeout = 800})
   *     .waitUntilDone();
   *
   * chassis.stop();
   */
}