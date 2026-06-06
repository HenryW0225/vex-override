#include "stopwatch.h"

using namespace barc;

Stopwatch::Stopwatch() { Stopwatch{""}; }

Stopwatch::Stopwatch(std::string name) {
  this->name = name;
  reset();
}

void Stopwatch::setName(std::string name) { this->name = name; }

uint32_t Stopwatch::get() { return pros::millis() - startTime; }

void Stopwatch::reset() { startTime = pros::millis(); }

std::ostream &Stopwatch::operator<<(std::ostream &out) {
  out << name << ": " << get() << " ms elapsed.";
  return out;
};