#pragma once

#include "barc/allianceColor.hpp"

namespace barc {
enum AutonType { LEFT_MATCH, RIGHT_MATCH, SKILLS, DRIVE_TEST };
}

extern barc::AllianceColor color;
extern barc::AutonType autonType;

namespace auton {

void leftMatch();
void rightMatch();
void skills();
void driveTest();

// Sets a Red-alliance starting pose and rotates it 180 degrees for Blue.
void setMatchStartPosition(float x, float y, float heading);

} // namespace auton
