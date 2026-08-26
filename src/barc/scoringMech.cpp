#include "scoringMech.hpp"
#include "barc/log.hpp"

using namespace barc;

ScoringMech::ScoringMech(pros::Motor cascadeLeft, pros::Motor cascadeRight, pros::Rotation cascadeRotation,
                         pros::Motor intakeMotor, barc::Piston clawPistonPort, barc::Piston raisePistonPort)
    : cascadeLeft(cascadeLeft), cascadeRight(cascadeRight), intake(intakeMotor), clawPiston(clawPistonPort),
      raisePiston(raisePistonPort) {}