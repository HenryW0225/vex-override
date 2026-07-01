#include "autons.h"
#include "barc/exitCondition.hpp"
#include "barc/log.hpp"
#include "barc/pid.hpp"
#include "barc/stopwatch.h"
#include "barc/timer.hpp"
#include "barc/util.hpp"
#include "config.hpp"
#include "pros/misc.h"
#include "pros/rtos.hpp"

using namespace barc;

// Cascade
Cascade::Cascade(pros::Motor &motor, pros::Rotation &rotation) : motor(motor), rotation(rotation) {}

void Cascade::move(int voltage) { motor.move(voltage); }

void Cascade::setBrakeMode(pros::motor_brake_mode_e brakeMode) { motor.set_brake_mode(brakeMode); }

void Cascade::moveToPosition(int stage) {}

// FourBar
FourBar::FourBar(pros::Motor &motor) : motor(motor) {}

void FourBar::move(int voltage) { motor.move(voltage); }