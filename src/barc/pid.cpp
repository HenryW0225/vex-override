#include "barc/pid.hpp"
#include <cmath>

using namespace barc;

PID::PID(float kP, float kI, float kD, float windupRange) : kP(kP), kI(kI), kD(kD), windupRange(windupRange) {}

float PID::update(const float error) {
  // drop the accumulator when the error crosses zero, so windup from the approach
  // cannot cancel the correction on the way back
  if (error * prevError < 0)
    integral = 0;
  // only integrate inside the windup zone so the long approach can't build the
  // accumulator; outside the zone keep it cleared
  if (windupRange != 0 && std::fabs(error) > windupRange)
    integral = 0;
  else
    integral += error;

  // calculate derivative
  const float derivative = error - prevError;
  prevError = error;

  // calculate output
  return error * kP + integral * kI + derivative * kD;
}

void PID::reset() {
  integral = 0;
  prevError = 0;
}

std::string PID::toString() const {
  return "{" + std::to_string(kP) + ", " + std::to_string(kI) + ", " + std::to_string(kD) + "}";
}

bool PID::operator==(const PID &other) const { return kP == other.kP && kI == other.kI && kD == other.kD; }

void PID::set(float kP, float kI, float kD) {
  this->kP = kP;
  this->kI = kI;
  this->kD = kD;
}

PID barc::placeholderPID{0, 0, 0};