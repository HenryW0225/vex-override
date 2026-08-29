#include "scoringMech.hpp"
#include "barc/log.hpp"

using namespace barc;

ScoringMech::ScoringMech(pros::Motor cascadeLeft, pros::Motor cascadeRight, pros::Motor intakeMotor,
                         barc::Piston clawPiston, barc::Piston raisePiston)
    : cascadeLeft(cascadeLeft), cascadeRight(cascadeRight), intake(intakeMotor), clawPiston(clawPiston),
      raisePiston(raisePiston) {}

void ScoringMech::initialize() {
  cascadeLeft.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  cascadeRight.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  intake.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);

  cascadeLeft.tare_position();
  cascadeRight.tare_position();
}
void ScoringMech::moveIntake(int voltage) { intake.move(voltage); }
