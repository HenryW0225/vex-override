#pragma once

#include "barc/allianceColor.hpp"

namespace barc {
enum AutonType {
  LEFT_MATCH,
  LEFT_MATCH_2,
  LEFT_MATCH_3,
  RIGHT_MATCH,
  RIGHT_MATCH_2,
  RIGHT_MATCH_3,
  LEFT_ELIMS,
  RIGHT_ELIMS,
  SKILLS,
  DRIVE_TEST
};
}

extern barc::AllianceColor color;
extern barc::AutonType autonType;

namespace auton {

void leftMatch();
void leftMatch2();
void leftMatch3();
void rightMatch();
void rightMatch2();
void rightMatch3();
void leftElims();
void leftElimAlt();
void rightElims();
void skills();
void driveTest();

// Sets a Red-alliance starting pose and rotates it 180 degrees for Blue.
void setMatchStartPosition(float x, float y, float heading);

} // namespace auton
