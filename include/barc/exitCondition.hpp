#pragma once

namespace barc {

class ExitCondition {
public:
  ExitCondition(const float range, const int time);
  bool getExit();
  bool update(const float input);
  void reset();

private:
  const float range;
  const int time;
  int startTime = -1;
  bool done = false;
};

} // namespace barc