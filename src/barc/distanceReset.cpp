#include "barc/distanceReset.hpp"
#include "barc/log.hpp"
#include "barc/pose.hpp"
#include "util.hpp"
#include <cmath>

using namespace barc;

bool barc::distanceResetFront(Odometry &odom, pros::Distance &distance) {
  Pose pose = odom.getPose();

  float x = pose.x;
  float y = pose.y;
  float theta = sanitizeAngle(pose.theta, false);

  const float MM_TO_INCH = 25.4;
  float distanceValue = distance.get() / MM_TO_INCH;

  if (distanceValue > 48 || distanceValue < 0) {
    return false;
  }

  float angle, angleRad, distanceToWall, newOdomPos;

  const float wallDistanceFromCenter = 67.8;

  if (x < 0 && y < 0) { // third quadrant (-x, -y)
    if (theta > 260 && theta < 280) {
      angle = theta - 270;
      angleRad = angle * M_PI / 180;

      distanceToWall = distanceValue * cos(angleRad);
      logMessage(TRACE, "%f\n", distanceToWall);

      newOdomPos = wallDistanceFromCenter - distanceToWall;

      // odom.setPose(Pose(-newOdomPos, y, theta), false);
      logMessage(DEBUG, "{%.1f, %.1f, %.1f}, new x pos reset: %.2f, {%.1f, %.1f, %.1f}, distance reading: %.2f\n", x, y,
                 theta, newOdomPos, -newOdomPos, y, theta, distanceValue);
    }

    else {
      return false;
    }
  }

  else if (x < 0 && y > 0) { // second quadrant (-x, +y)
    if (theta > 260 && theta < 280) {
      angle = theta - 270;
      angleRad = angle * M_PI / 180;

      distanceToWall = distanceValue * cos(angleRad);
      logMessage(TRACE, "%f\n", distanceToWall);

      newOdomPos = wallDistanceFromCenter - distanceToWall;

      // odom.setPose(Pose(-newOdomPos, y, theta), false);
      logMessage(DEBUG, "{%.1f, %.1f, %.1f}, new x pos reset: %.2f, {%.1f, %.1f, %.1f}\n", x, y, theta, newOdomPos,
                 -newOdomPos, y, theta);
    }

    else {
      return false;
    }
  }

  return true;
}

bool barc::distanceResetLeft(Odometry &odom, pros::Distance &distance) {
  Pose pose = odom.getPose();

  float x = pose.x;
  float y = pose.y;
  float theta = sanitizeAngle(pose.theta, false);

  const float MM_TO_INCH = 25.4;
  float distanceValue = distance.get() / MM_TO_INCH;

  if (distanceValue > 48 || distanceValue < 0) {
    return false;
  }

  float angle, angleRad, distanceToWall, newOdomPos;

  const float wallDistanceFromCenter = 67.3;

  if (x < 0 && y < 0) { // third quadrant (-x, -y)
    if (theta > 260 && theta < 280) {
      angle = theta - 270;
      angleRad = angle * M_PI / 180;

      distanceToWall = distanceValue * cos(angleRad);
      logMessage(TRACE, "%f\n", distanceToWall);

      newOdomPos = wallDistanceFromCenter - distanceToWall;

      // odom.setPose(Pose(x, -newOdomPos, theta), false);
      logMessage(DEBUG, "{%.1f, %.1f, %.1f}, new y pos reset: %.2f, {%.1f, %.1f, %.1f}\n", x, y, theta, newOdomPos, x,
                 newOdomPos, theta);
    }

    else {
      return false;
    }
  }

  return true;
}

bool barc::distanceResetRight(Odometry &odom, pros::Distance &distance) {
  Pose pose = odom.getPose();

  float x = pose.x;
  float y = pose.y;
  float theta = sanitizeAngle(pose.theta, false);

  const float MM_TO_INCH = 25.4;
  float distanceValue = distance.get() / MM_TO_INCH;

  if (distanceValue > 48 || distanceValue < 0) {
    return false;
  }

  float angle, angleRad, distanceToWall, newOdomPos;

  const float wallDistanceFromCenter = 66.6;

  if (x < 0 && y > 0) { // second quadrant (-x, +y)
    if (theta > 260 && theta < 280) {
      angle = theta - 270;
      angleRad = angle * M_PI / 180;

      distanceToWall = distanceValue * cos(angleRad);
      logMessage(TRACE, "%f\n", distanceToWall);

      newOdomPos = wallDistanceFromCenter - distanceToWall;

      // odom.setPose(Pose(x, newOdomPos, theta), false);
      logMessage(DEBUG, "{%.1f, %.1f, %.1f}, new y pos reset: %.2f, {%.1f, %.1f, %.1f}\n", x, y, theta, newOdomPos, x,
                 newOdomPos, theta);
    }

    else {
      return false;
    }
  }

  return true;
}

bool barc::angleResetRight(Odometry &odom, pros::Distance &distanceFront, pros::Distance &distanceBack) {
  Pose pose = odom.getPose();

  float x = pose.x;
  float y = pose.y;
  float theta = sanitizeAngle(pose.theta, false);

  const float MM_TO_INCH = 25.4;
  const float buildError = 0.2;
  float distanceFrontValue = distanceFront.get() / MM_TO_INCH;
  float distanceBackValue = distanceBack.get() / MM_TO_INCH;
  distanceBackValue += buildError;

  float opposite = distanceFrontValue - distanceBackValue; // distance between readings
  const float adjacent = 10.5;                             // distance between distance sensors
  float angleRad = atan(opposite / adjacent);
  float angleDeg = angleRad * 180 / M_PI;

  if (theta < 10 || theta > 350) {
    float newTheta = sanitizeAngle(0 + angleDeg, false);
    // odom.setPose(Pose(x, y, newTheta), false);
    logMessage(DEBUG, "new theta reset: %.2f (old was %.2f)\n", newTheta, theta);
    return true;
  } else if (theta > 80 && theta < 100) {
    float newTheta = sanitizeAngle(90 + angleDeg, false);
    // odom.setPose(Pose(x, y, newTheta), false);
    logMessage(DEBUG, "new theta reset: %.2f (old was %.2f)\n", newTheta, theta);
    return true;
  } else if (theta > 170 && theta < 190) {
    float newTheta = sanitizeAngle(180 + angleDeg, false);
    // odom.setPose(Pose(x, y, newTheta), false);
    logMessage(DEBUG, "new theta reset: %.2f (old was %.2f)\n", newTheta, theta);
    return true;
  } else if (theta > 260 && theta < 280) {
    float newTheta = sanitizeAngle(270 + angleDeg, false);
    // odom.setPose(Pose(x, y, newTheta), false);
    logMessage(DEBUG, "new theta reset: %.2f (old was %.2f)\n", newTheta, theta);
    return true;
  }

  return false;
}

bool barc::resetRight(Odometry &odom, pros::Distance &distanceFront, pros::Distance &distanceBack) {
  bool angleReset = angleResetRight(odom, distanceFront, distanceBack);
  bool distanceReset = distanceResetRight(odom, distanceFront);

  return angleReset && distanceReset;
}