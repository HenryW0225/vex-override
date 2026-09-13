#pragma once

#include <cmath>
#include <string>

namespace barc {

class PID {
public:
  PID(float kP, float kI, float kD);
  float update(float error);
  void reset();
  std::string toString() const;
  bool operator==(const PID &other) const;
  void set(float kP, float kI, float kD);

private:
  float kP;
  float kI;
  float kD;

  float integral = 0;
  float prevError = 0;
};

extern PID placeholderPID;

struct DynamicPID {
  PID pid;
  float minThreshold = 0;
  float maxThreshold = INFINITY;
};

} // namespace barc