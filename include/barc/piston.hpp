#pragma once

#include "pros/adi.hpp"
#include <cstdint>

namespace barc {
class Piston {
public:
  enum PistonState { OPEN, CLOSED };

  Piston(std::vector<std::uint8_t> adi_ports) : adi_ports(adi_ports) {
    for (std::uint8_t port : adi_ports) {
      pistons.emplace_back(port, false);
    }
  }

  void setValue(PistonState state) {
    if (state == OPEN) {
      setValue(true);
    } else {
      setValue(false);
    }
  }

  void setValue(bool value) {
    state = value;
    for (pros::adi::Pneumatics &piston : pistons) {
      piston.set_value(value);
    }
  }

  bool getValue() { return state; }

  void toggle() { setValue(!state); }

private:
  std::vector<std::uint8_t> adi_ports;
  std::vector<pros::adi::Pneumatics> pistons;
  bool state = false;
};
} // namespace barc