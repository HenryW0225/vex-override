#include "barc/timer.hpp"
#include "pros/rtos.hpp"

using namespace barc;

Timer::Timer(uint32_t time) : period(time) { lastTime = pros::millis(); }

uint32_t Timer::getTimeLeft() {
  const uint32_t time = pros::millis();
  timeWaited += time - lastTime;
  lastTime = time;
  return timeWaited >= period ? 0 : period - timeWaited;
}

uint32_t Timer::getTimePassed() {
  const uint32_t time = pros::millis();
  timeWaited += time - lastTime;
  lastTime = time;
  return timeWaited;
}

bool Timer::isDone() {
  const uint32_t time = pros::millis();
  timeWaited += time - lastTime;
  lastTime = time;
  return timeWaited >= period;
}

void Timer::set(uint32_t time) {
  period = time; // set how long to wait
  reset();
}

void Timer::reset() {
  timeWaited = 0;
  lastTime = pros::millis();
}

void Timer::waitUntilDone() {
  do
    pros::delay(5);
  while (!this->isDone());
}
