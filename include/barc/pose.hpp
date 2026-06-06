#pragma once

namespace barc {

class Pose {
public:
  float x;
  float y;
  float theta;

  Pose(float x, float y, float theta = 0);
  Pose(const Pose &other);
  Pose operator+(const Pose &other) const;
  Pose operator-(const Pose &other) const;
  float operator*(const Pose &other) const;
  Pose operator*(const float &other) const;
  Pose operator/(const float &other) const;

  Pose lerp(Pose other, float t) const;
  float distance(Pose other) const;
  float angle(Pose other) const;
  Pose rotate(float angle) const;
};

} // namespace barc