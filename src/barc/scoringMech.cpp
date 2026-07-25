#include "barc/scoringMech.hpp"

using namespace barc;

// Cascade
Cascade::Cascade(pros::Motor &motor, pros::Rotation &rotation) : motor(motor), rotation(rotation) {}

void Cascade::move(int voltage) { motor.move(voltage); }

void Cascade::setBrakeMode(pros::motor_brake_mode_e brakeMode) { motor.set_brake_mode(brakeMode); }

void Cascade::moveToPosition(int stage) {}

// TwoBar
TwoBar::TwoBar(pros::Motor &motor, pros::Rotation &rotation) : motor(motor), rotation(rotation) {}

void TwoBar::move(int voltage) { motor.move(voltage); }

void TwoBar::setBrakeMode(pros::motor_brake_mode_e brakeMode) { motor.set_brake_mode(brakeMode); }

// Intake
Intake::Intake(pros::Motor &motor) : motor(motor) {}

void Intake::move(int voltage) { motor.move(voltage); }

void Intake::setBrakeMode(pros::motor_brake_mode_e brakeMode) { motor.set_brake_mode(brakeMode); }

// Claw
Claw::Claw(pros::Motor &motor, pros::Rotation &rotation) : motor(motor), rotation(rotation) {}

void Claw::move(int voltage) { motor.move(voltage); }

void Claw::setBrakeMode(pros::motor_brake_mode_e brakeMode) { motor.set_brake_mode(brakeMode); }
