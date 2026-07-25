#pragma once

#include "api.hpp"
#include "pros/adi.hpp"
#include "pros/motors.hpp"
#include "pros/rotation.hpp"

namespace barc {

class Cascade {
public:
  Cascade(pros::Motor &motor, pros::Rotation &rotation);

  void move(int voltage);
  void setBrakeMode(pros::motor_brake_mode_e brakeMode);

  void moveToPosition(int stage);

private:
  pros::Motor &motor;
  pros::Rotation &rotation;

  int currentStage = 0;
};

class TwoBar {
public:
  TwoBar(pros::Motor &motor, pros::Rotation &rotation);

  void move(int voltage);

  void setBrakeMode(pros::motor_brake_mode_e brakeMode);

private:
  pros::Motor &motor;
  pros::Rotation &rotation;
};

class Intake {
public:
  Intake(pros::Motor &motor);

  void move(int voltage);
  void setBrakeMode(pros::motor_brake_mode_e brakeMode);

private:
  pros::Motor &motor;
};

class Claw {
public:
  Claw(pros::Motor &motor, pros::Rotation &rotation);

  void move(int voltage);
  void setBrakeMode(pros::motor_brake_mode_e brakeMode);

private:
  pros::Motor &motor;
  pros::Rotation &rotation;
};

class Gripper {
public:
  Gripper(pros::Motor &motor);

  void move(int voltage);
  void setBrakeMode(pros::motor_brake_mode_e brakeMode);

private:
  pros::Motor &motor;
};

} // namespace barc