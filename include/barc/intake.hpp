#pragma once

#include "pros/motors.hpp"

namespace barc {

class Intake {
public:
  explicit Intake(pros::Motor &motor);

  void initialize();
  void forward();
  void forward(int percent = 100);
  void reverse();
  void stop();

private:
  pros::Motor &motor;

  static constexpr int SPEED = 600;
};

} // namespace barc
