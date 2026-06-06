#include "barc/pose.hpp"
#include <cmath>

using namespace barc;

Pose::Pose(float x, float y, float theta) {
  this->x = x;
  this->y = y;
  this->theta = theta;
}

Pose::Pose(const Pose &other) {
  this->x = other.x;
  this->y = other.y;
  this->theta = other.theta;
}

Pose Pose::operator+(const Pose &other) const { return Pose(this->x + other.x, this->y + other.y, this->theta); }

Pose Pose::operator-(const Pose &other) const { return Pose(this->x - other.x, this->y - other.y, this->theta); }

float Pose::operator*(const Pose &other) const { return this->x * other.x + this->y * other.y; }

Pose Pose::operator*(const float &other) const { return Pose(this->x * other, this->y * other, this->theta); }

Pose Pose::operator/(const float &other) const { return Pose(this->x / other, this->y / other, this->theta); }

Pose Pose::lerp(Pose other, float t) const {
  return Pose(this->x + (other.x - this->x) * t, this->y + (other.y - this->y) * t, this->theta);
}

float Pose::distance(Pose other) const { return std::hypot(this->x - other.x, this->y - other.y); }

float Pose::angle(Pose other) const { return std::atan2(other.y - this->y, other.x - this->x); }

Pose Pose::rotate(float angle) const {
  return Pose(this->x * std::cos(angle) - this->y * std::sin(angle),
              this->x * std::sin(angle) + this->y * std::cos(angle), this->theta);
}