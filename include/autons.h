#pragma once

#include "barc/allianceColor.hpp"

namespace barc {

// order must match the selector button order in selector.cpp
enum AutonType {
  LEFT_3PIN,
  RIGHT_3PIN,
  LEFT_4PIN,
  RIGHT_4PIN,
  LEFT_SWP,
  RIGHT_SWP,
  SKILLS,
  DRIVE_TEST
};

// match autons are mirrored for Blue; skills and drive test are not
inline bool isMatchAuton(AutonType type) { return type != SKILLS && type != DRIVE_TEST; }

} // namespace barc

extern barc::AllianceColor color;
extern barc::AutonType autonType;

namespace auton {

void leftSwp();
void rightSwp();
void left3Pin();
void right3Pin();
void left4Pin();
void right4Pin();
void skills();
void driveTest();

// Sets a Red-alliance starting pose and rotates it 180 degrees for Blue.
void setMatchStartPosition(float x, float y, float heading);

// Clears the scored goal, then lowers the cascade for as long as autonomous remains enabled.
void finishAuton();

} // namespace auton
