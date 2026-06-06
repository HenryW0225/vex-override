#include "barc/pid.hpp"
#include "log.hpp"

using namespace barc;

PID::PID(float kP, float kI, float kD) : kP(kP), kI(kI), kD(kD) {}

float PID::update(const float error) {
  // calculate integral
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

PID barc::placeholderPID{0, 0, 0};