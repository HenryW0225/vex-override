#pragma once

#include "barc/chassis.hpp"
#include "pose.hpp"
#include <cmath>
#include <vector>

namespace barc {
constexpr float degToRad(float deg) { return deg * M_PI / 180; }
constexpr float radToDeg(float rad) { return rad * 180 / M_PI; }
constexpr float mmToIn(float mm) { return mm / 25.4; }
constexpr float inToMm(float in) { return in * 25.4; }

float sanitizeAngle(float angle, bool radians);
float angleError(float target, float position, bool radians = true);
float angleError(float target, float position, bool radians, AngularDirection direction);
float slewValue(float target, float current, float maxChange);
float reduce_negative_180_to_180(float angle);
template <typename T> constexpr T sgn(T value) { return value < 0 ? -1 : 1; };
float getCurvature(Pose pose, Pose other);
}; // namespace barc