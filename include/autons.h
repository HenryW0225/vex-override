#pragma once

#include "barc/allianceColor.hpp"

namespace barc {
enum AutonType {
  LEFT_FAR_2PIN,
  LEFT_CLOSE_2PIN,
  LEFT_3PIN,
  RIGHT_FAR_2PIN,
  RIGHT_CLOSE_2PIN,
  RIGHT_3PIN,
  LEFT_ELIMS,
  RIGHT_ELIMS,
  SKILLS,
  DRIVE_TEST
};
}

extern barc::AllianceColor color;
extern barc::AutonType autonType;

namespace auton {

void leftFar2pin();
void leftClose2pin();
void left3pin();
void rightFar2pin();
void rightClose2pin();
void right3pin();
void leftElims();
void leftElimAlt();
void rightElims();
void skills();
void driveTest();

// Sets a Red-alliance starting pose and rotates it 180 degrees for Blue.
void setMatchStartPosition(float x, float y, float heading);

} // namespace auton
