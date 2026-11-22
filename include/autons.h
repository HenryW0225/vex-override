#pragma once

#include "barc/allianceColor.hpp"

namespace barc {

// order must match the selector button order in selector.cpp
enum AutonType {
  LEFT_3PIN,
  RIGHT_3PIN_ELIM,
  LEFT_4PIN,
  RIGHT_4PIN,
  LEFT_SWP,
  RIGHT_SWP,
  SKILLS,
  DRIVE_TEST,
  MOTOR_TEST,
  RIGHT_3PIN_QUAL
};

// match autons are mirrored for Blue; skills and test routines are not
inline bool isMatchAuton(AutonType type) {
  return type != SKILLS && type != DRIVE_TEST && type != MOTOR_TEST;
}

} // namespace barc

extern barc::AllianceColor color;
extern barc::AutonType autonType;

namespace auton {

void leftSwp();
void rightSwp();
void left3Pin();
void right3PinElim();
void right3PinQual();
void left4Pin();
void right4Pin();
void skills();
void driveTest();
void motorTest();

// Sets a Red-alliance starting pose and rotates it 180 degrees for Blue.
void setMatchStartPosition(float x, float y, float heading);

} // namespace auton
