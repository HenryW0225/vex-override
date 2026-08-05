#pragma once

#include "barc/allianceColor.hpp"

namespace barc {
enum AutonType { LEFT_MATCH, LEFT_MATCH_2, RIGHT_MATCH, LEFT_ELIMS, RIGHT_ELIMS, SKILLS, DRIVE_TEST };
}

extern barc::AllianceColor color;
extern barc::AutonType autonType;

namespace auton {

void leftMatch();
void leftMatch2();
void rightMatch();
void leftElims();
void leftElimAlt();
void rightElims();
void skills();
void driveTest();

// Sets a Red-alliance starting pose and rotates it 180 degrees for Blue.
void setMatchStartPosition(float x, float y, float heading);

} // namespace auton
