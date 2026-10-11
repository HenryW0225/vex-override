#pragma once

#include <cmath>
#include <string>

namespace barc {

class PID {
public:
  // windupRange: only accumulate the integral when |error| <= windupRange, so it
  // cleans up the last bit near the target instead of winding up on the approach.
  // 0 disables the zone (integrate always), matching the old behavior.
  PID(float kP, float kI, float kD, float windupRange = 0);
  float update(float error);
  void reset();
  std::string toString() const;
  bool operator==(const PID &other) const;
  void set(float kP, float kI, float kD);

private:
  float kP;
  float kI;
  float kD;
  float windupRange;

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