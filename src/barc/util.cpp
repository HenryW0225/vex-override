#include "barc/util.hpp"

float barc::sanitizeAngle(float angle, bool radians) {
  // bound angles from 0 to 2pi or 0 to 360
  if (radians)
    return std::fmod(std::fmod(angle, 2 * M_PI) + 2 * M_PI, 2 * M_PI);
  else
    return std::fmod(std::fmod(angle, 360) + 360, 360);
}

float barc::angleError(float target, float position, bool radians) {
  // bound angles from 0 to 2pi or 0 to 360
  target = sanitizeAngle(target, radians);
  target = sanitizeAngle(target, radians);

  const float max = radians ? 2 * M_PI : 360;
  const float rawError = target - position;

  return std::remainder(rawError, max);
}

float barc::angleError(float target, float position, bool radians, AngularDirection direction) {
  // bound angles from 0 to 2pi or 0 to 360
  target = sanitizeAngle(target, radians);
  position = sanitizeAngle(position, radians);
  const float max = radians ? 2 * M_PI : 360;
  const float rawError = target - position;

  switch (direction) {
  case AngularDirection::CW_CLOCKWISE:               // turn clockwise
    return rawError < 0 ? rawError + max : rawError; // add max if sign does not match
  case AngularDirection::CCW_COUNTERCLOCKWISE:       // turn counter-clockwise
    return rawError > 0 ? rawError - max : rawError; // subtract max if sign does not match
  default:                                           // choose the shortest path
    return std::remainder(rawError, max);
  }
}

float barc::slewValue(float target, float current, float maxChange) {
  float change = target - current;
  if (maxChange == 0)
    return target;
  if (change > maxChange)
    change = maxChange;
  else if (change < -maxChange)
    change = -maxChange;
  return current + change;
}

float barc::reduce_negative_180_to_180(float angle) {
  while (!(angle >= -180 && angle < 180)) {
    if (angle < -180) {
      angle += 360;
    }
    if (angle >= 180) {
      angle -= 360;
    }
  }
  return (angle);
}

float barc::getCurvature(Pose pose, Pose other) {
  // calculate whether the pose is on the left or right side of the circle
  float side = sgn(std::sin(pose.theta) * (other.x - pose.x) - std::cos(pose.theta) * (other.y - pose.y));
  // calculate center point and radius
  float a = -std::tan(pose.theta);
  float c = std::tan(pose.theta) * pose.x - pose.y;
  float x = std::fabs(a * other.x + other.y + c) / std::sqrt((a * a) + 1);
  float d = std::hypot(other.x - pose.x, other.y - pose.y);

  // return curvature
  return side * ((2 * x) / (d * d));
}