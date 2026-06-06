#include "barc/allianceColor.hpp"
#include "barc/api.hpp"

namespace barc {
enum AutonType {
  SIX_WING,
  FOUR_WING,
  FOUR_THREE,
  SOLO_AWP,
  SOLO_AWP_SAFE,
  SIX_THREE,
  SEVEN_COUNTER,
  FOUR_THREE_COUNTER,
  SKILLS
};
}

extern barc::AllianceColor color;
extern barc::WingConfiguration wingConfig;
extern barc::AutonType autonType;
extern barc::AutonSide side;

namespace auton {

void six_wing();
void four_wing();
void four_three();
void solo_awp();
void solo_awp_safe();
void six_three();
void seven_counter();
void four_three_counter();

void skills();

} // namespace auton