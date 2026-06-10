#include "barc/allianceColor.hpp"

namespace barc {
enum AutonType {
  PLACEHOLDER_1,
  PLACEHOLDER_2,
  PLACEHOLDER_3,
  PLACEHOLDER_4,
  PLACEHOLDER_5,
  PLACEHOLDER_6,
  PLACEHOLDER_7,
  PLACEHOLDER_8,
  SKILLS
};
}

extern barc::AllianceColor color;
extern barc::WingConfiguration wingConfig;
extern barc::AutonType autonType;
extern barc::AutonSide side;

namespace auton {

void placeholder_1();
void placeholder_2();
void placeholder_3();
void placeholder_4();
void placeholder_5();
void placeholder_6();
void placeholder_7();
void placeholder_8();

void skills();

} // namespace auton