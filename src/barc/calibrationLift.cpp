#include "barc/calibrationLift.hpp"

#if CALIBRATION_BUILD

#include "barc/log.hpp"
#include "barc/piston.hpp"
#include "pros/rtos.hpp"
#include "pros/screen.hpp"
#include <algorithm>
#include <array>
#include <cmath>

namespace barc::calibration_lift {
namespace {

constexpr int upRpm = 200;
constexpr int downVoltageMv = 4000;
constexpr int bottomVoltageMv = 1800;
constexpr int downRampStepMv = 250;
constexpr double topContactMinimumDeg = 3300;
constexpr double hardTopDeg = 3500;
constexpr double bottomPositionDeg = 5;
constexpr double hardBottomDeg = -30;
constexpr double bottomSlowdownDeg = 500;
constexpr double startWindowDeg = 30;
constexpr double minimumProgressDeg = 0.5;
constexpr int contactCycles = 8;
constexpr int jamCycles = 50;
constexpr std::uint32_t clampWaitMs = 300;
constexpr std::uint32_t topSettleMs = 250;
constexpr std::uint32_t cycleTimeoutMs = 12000;
constexpr std::uint32_t telemetryIntervalMs = 50;

} // namespace

bool tensionMotor(pros::Motor &motor, int &resistanceCycles, bool checkResistance) {
  if (resistanceCycles >= tensionConfirmCycles) {
    motor.brake();
    return true;
  }

  motor.move_voltage(tensionVoltageMv);
  if (!checkResistance)
    return false;

  const bool resistance = std::fabs(motor.get_actual_velocity()) <= tensionMaximumRpm &&
                          motor.get_current_draw() >= tensionMinimumCurrentMa;
  resistanceCycles = resistance ? resistanceCycles + 1 : 0;
  if (resistanceCycles >= tensionConfirmCycles) {
    motor.brake();
    return true;
  }
  return false;
}

void runCycle(pros::Controller &controller, Piston &raisePiston,
              pros::Motor &cascadeLeft, pros::Motor &cascadeRight, int &cycleNumber) {
  const std::array<double, 2> initial = {cascadeRight.get_position(), cascadeLeft.get_position()};
  if (std::fabs(initial[0]) > startWindowDeg || std::fabs(initial[1]) > startWindowDeg) {
    logMessage(DEBUG,
               "CALIBRATION_LIFT_REJECT,time_ms=%u,reason=NOT_AT_BOTTOM,right_pos=%.1f,left_pos=%.1f,"
               "start_window=%.1f\n",
               pros::millis(), initial[0], initial[1], startWindowDeg);
    pros::screen::erase();
    pros::screen::print(pros::E_TEXT_SMALL, 0, "LIFT TEST NOT STARTED                        ");
    pros::screen::print(pros::E_TEXT_SMALL, 1, "Lift must be at the bottom first             ");
    pros::screen::print(pros::E_TEXT_SMALL, 2, "Right:%7.1f  Left:%7.1f                  ", initial[0], initial[1]);
    pros::screen::print(pros::E_TEXT_SMALL, 3, "Press DOWN to zero at the physical bottom    ");
    return;
  }

  const int cycle = ++cycleNumber;
  pros::Motor *motors[] = {&cascadeRight, &cascadeLeft};
  const char *motorNames[] = {"RIGHT", "LEFT"};
  int minimumBattery = pros::battery::get_voltage();
  double maximumOffset = 0;
  const std::uint32_t cycleStart = pros::millis();
  const auto aborted = [&controller]() {
    return controller.get_digital(pros::E_CONTROLLER_DIGITAL_X);
  };

  struct Reading {
    double rpm;
    int current;
    double torque;
    double temperature;
  };

  const auto sample = [&](const char *phase, const std::array<int, 2> &commands,
                          double startingOffset) {
    std::array<Reading, 2> readings{};
    for (int i = 0; i < 2; ++i) {
      readings[i] = {motors[i]->get_actual_velocity(), motors[i]->get_current_draw(),
                     motors[i]->get_torque(), motors[i]->get_temperature()};
    }

    const double rightPosition = motors[0]->get_position();
    const double leftPosition = motors[1]->get_position();
    const double offset = rightPosition - leftPosition - startingOffset;
    maximumOffset = std::max(maximumOffset, std::fabs(offset));
    minimumBattery = std::min(minimumBattery, int(pros::battery::get_voltage()));
    logMessage(TELEMETRY,
               "CALIBRATION_LIFT_DATA,%u,cycle=%d,elapsed_ms=%u,phase=%s,right_cmd=%d,left_cmd=%d,"
               "right_pos=%.1f,left_pos=%.1f,offset=%.1f,right_rpm=%.1f,left_rpm=%.1f,"
               "right_current_mA=%d,left_current_mA=%d,right_torque_Nm=%.3f,left_torque_Nm=%.3f,"
               "right_temp_C=%.1f,left_temp_C=%.1f,battery_mV=%d\n",
               pros::millis(), cycle, pros::millis() - cycleStart, phase, commands[0],
               commands[1], rightPosition, leftPosition, offset, readings[0].rpm,
               readings[1].rpm, readings[0].current, readings[1].current,
               readings[0].torque, readings[1].torque, readings[0].temperature,
               readings[1].temperature, pros::battery::get_voltage());
  };

  const char *result = "COMPLETE";
  bool failed = false;
  std::uint32_t upTime = 0;
  std::uint32_t downTime = 0;
  std::array<double, 2> top{};
  std::array<double, 2> bottom{};

  logMessage(DEBUG,
             "CALIBRATION_LIFT_START,time_ms=%u,cycle=%d,up_rpm=%d,down_mV=%d,bottom_mV=%d,"
             "top_contact_min=%.1f,hard_top=%.1f\n",
             cycleStart, cycle, upRpm, downVoltageMv, bottomVoltageMv,
             topContactMinimumDeg, hardTopDeg);

  raisePiston.setValue(true);
  while (pros::millis() - cycleStart < clampWaitMs) {
    if (aborted()) {
      result = "DRIVER_ABORT";
      failed = true;
      break;
    }
    pros::delay(10);
  }

  if (!failed) {
    cascadeLeft.tare_position();
    cascadeRight.tare_position();
    for (pros::Motor *motor : motors)
      motor->set_brake_mode(pros::MotorBrake::hold);

    const std::uint32_t upStart = pros::millis();
    std::uint32_t lastTelemetry = 0;
    std::array<double, 2> previous = {0, 0};
    std::array<int, 2> blocked = {0, 0};
    std::array<bool, 2> done = {false, false};
    std::array<int, 2> commands = {upRpm, upRpm};

    while (!failed && (!done[0] || !done[1])) {
      const std::uint32_t now = pros::millis();
      const std::array<double, 2> position = {motors[0]->get_position(),
                                               motors[1]->get_position()};
      if (aborted()) {
        result = "DRIVER_ABORT";
        failed = true;
      } else if (now - cycleStart >= cycleTimeoutMs) {
        result = "CYCLE_TIMEOUT";
        failed = true;
      } else if (position[0] >= hardTopDeg || position[1] >= hardTopDeg) {
        result = "HARD_TOP_LIMIT";
        failed = true;
      }

      for (int i = 0; i < 2; ++i) {
        if (!done[i]) {
          blocked[i] = std::fabs(position[i] - previous[i]) <= minimumProgressDeg
                           ? blocked[i] + 1
                           : 0;
          if (position[i] >= topContactMinimumDeg && blocked[i] >= contactCycles) {
            done[i] = true;
            logMessage(DEBUG,
                       "CALIBRATION_LIFT_CONTACT,time_ms=%u,cycle=%d,motor=%s,pos=%.1f,rpm=%.1f,"
                       "current_mA=%d,torque_Nm=%.3f\n",
                       now, cycle, motorNames[i], position[i], motors[i]->get_actual_velocity(),
                       motors[i]->get_current_draw(), motors[i]->get_torque());
          } else if (position[i] < topContactMinimumDeg && blocked[i] >= jamCycles) {
            result = i == 0 ? "RIGHT_MID_TRAVEL_JAM" : "LEFT_MID_TRAVEL_JAM";
            failed = true;
          }
        }
        commands[i] = failed || done[i] ? 0 : upRpm;
        if (commands[i] == 0)
          motors[i]->brake();
        else
          motors[i]->move_velocity(commands[i]);
        previous[i] = position[i];
      }

      if (now - lastTelemetry >= telemetryIntervalMs) {
        sample("UP", commands, 0);
        lastTelemetry = now;
      }
      pros::delay(10);
    }

    for (int i = 0; i < 2; ++i) {
      motors[i]->brake();
      top[i] = motors[i]->get_position();
    }
    upTime = pros::millis() - upStart;
  }

  if (!failed) {
    const std::uint32_t settleStart = pros::millis();
    while (pros::millis() - settleStart < topSettleMs) {
      if (aborted()) {
        result = "DRIVER_ABORT";
        failed = true;
        break;
      }
      pros::delay(10);
    }
  }

  if (!failed) {
    const std::uint32_t downStart = pros::millis();
    std::uint32_t lastTelemetry = 0;
    std::array<double, 2> previous = top;
    std::array<int, 2> blocked = {0, 0};
    std::array<bool, 2> done = {false, false};
    std::array<int, 2> commands = {0, 0};
    int downCommand = 0;

    while (!failed && (!done[0] || !done[1])) {
      const std::uint32_t now = pros::millis();
      const std::array<double, 2> position = {motors[0]->get_position(),
                                               motors[1]->get_position()};
      if (aborted()) {
        result = "DRIVER_ABORT";
        failed = true;
      } else if (now - cycleStart >= cycleTimeoutMs) {
        result = "CYCLE_TIMEOUT";
        failed = true;
      } else if (position[0] <= hardBottomDeg || position[1] <= hardBottomDeg) {
        result = "HARD_BOTTOM_LIMIT";
        failed = true;
      }

      downCommand = std::min(downVoltageMv, downCommand + downRampStepMv);
      for (int i = 0; i < 2; ++i) {
        if (!done[i]) {
          blocked[i] = previous[i] - position[i] <= minimumProgressDeg
                           ? blocked[i] + 1
                           : 0;
          if (position[i] <= bottomPositionDeg) {
            done[i] = true;
          } else if (blocked[i] >= jamCycles) {
            result = i == 0 ? "RIGHT_DOWN_JAM" : "LEFT_DOWN_JAM";
            failed = true;
          }
        }

        const double ratio = std::clamp(position[i] / bottomSlowdownDeg, 0.0, 1.0);
        const int limit = bottomVoltageMv + int(ratio * (downVoltageMv - bottomVoltageMv));
        commands[i] = failed || done[i] ? 0 : -std::min(downCommand, limit);
        if (commands[i] == 0)
          motors[i]->brake();
        else
          motors[i]->move_voltage(commands[i]);
        previous[i] = position[i];
      }

      if (now - lastTelemetry >= telemetryIntervalMs) {
        sample("DOWN", commands, top[0] - top[1]);
        lastTelemetry = now;
      }
      pros::delay(10);
    }

    for (int i = 0; i < 2; ++i) {
      motors[i]->brake();
      bottom[i] = motors[i]->get_position();
    }
    downTime = pros::millis() - downStart;
  }

  if (!failed) {
    int leftResistanceCycles = 0;
    int rightResistanceCycles = 0;
    bool leftDone = false;
    bool rightDone = false;
    const std::uint32_t tensionStart = pros::millis();
    logMessage(DEBUG, "CALIBRATION_EVENT,%u,event=SPOOL_TENSION_START,mV=%d\n",
               tensionStart, tensionVoltageMv);
    while (!failed) {
      const std::uint32_t now = pros::millis();
      if (aborted()) {
        result = "DRIVER_ABORT";
        failed = true;
        break;
      }
      const std::uint32_t elapsed = now - tensionStart;
      const bool checkResistance = elapsed >= tensionGraceMs;
      leftDone = tensionMotor(cascadeLeft, leftResistanceCycles, checkResistance);
      rightDone = tensionMotor(cascadeRight, rightResistanceCycles, checkResistance);
      if (leftDone && rightDone)
        break;
      if (elapsed >= tensionTimeoutMs) {
        result = "TENSION_TIMEOUT";
        failed = true;
        break;
      }
      pros::delay(10);
    }
    logMessage(DEBUG,
               "CALIBRATION_EVENT,%u,event=SPOOL_TENSION_DONE,reason=%s,right_done=%d,left_done=%d,"
               "right_pos=%.1f,left_pos=%.1f,offset=%.1f\n",
               pros::millis(), leftDone && rightDone ? "CONTACT" : result, rightDone, leftDone,
               cascadeRight.get_position(), cascadeLeft.get_position(),
               cascadeRight.get_position() - cascadeLeft.get_position());
  }

  cascadeLeft.set_brake_mode(pros::MotorBrake::brake);
  cascadeRight.set_brake_mode(pros::MotorBrake::brake);
  cascadeLeft.brake();
  cascadeRight.brake();

  const double finalRight = cascadeRight.get_position();
  const double finalLeft = cascadeLeft.get_position();
  logMessage(TELEMETRY,
             "CALIBRATION_LIFT_REPORT,cycle=%d,result=%s,total_ms=%u,up_ms=%u,down_ms=%u,"
             "top_right=%.1f,top_left=%.1f,top_offset=%.1f,bottom_right=%.1f,bottom_left=%.1f,"
             "bottom_offset=%.1f,final_right=%.1f,final_left=%.1f,final_offset=%.1f,max_offset=%.1f,"
             "min_battery_mV=%d\n",
             cycle, result, pros::millis() - cycleStart, upTime, downTime, top[0], top[1],
             top[0] - top[1], bottom[0], bottom[1], bottom[0] - bottom[1], finalRight,
             finalLeft, finalRight - finalLeft, maximumOffset, minimumBattery);

  pros::screen::erase();
  pros::screen::print(pros::E_TEXT_SMALL, 0, "LIFT CYCLE %d: %s                         ", cycle, result);
  pros::screen::print(pros::E_TEXT_SMALL, 1, "Up:%5.2fs  Down:%5.2fs  Total:%5.2fs       ", upTime / 1000.0,
                      downTime / 1000.0, (pros::millis() - cycleStart) / 1000.0);
  pros::screen::print(pros::E_TEXT_SMALL, 2, "Top R:%7.1f L:%7.1f off:%6.1f          ", top[0], top[1],
                      top[0] - top[1]);
  pros::screen::print(pros::E_TEXT_SMALL, 3, "Bottom R:%6.1f L:%6.1f off:%6.1f        ", bottom[0], bottom[1],
                      bottom[0] - bottom[1]);
  pros::screen::print(pros::E_TEXT_SMALL, 4, "Tension R:%6.1f L:%6.1f off:%6.1f       ", finalRight, finalLeft,
                      finalRight - finalLeft);
  pros::screen::print(pros::E_TEXT_SMALL, 5, "Max offset:%5.1f  Battery:%d mV          ", maximumOffset,
                      minimumBattery);
  pros::screen::print(pros::E_TEXT_SMALL, 6, "Detailed report printed to terminal           ");
  pros::screen::print(pros::E_TEXT_SMALL, 7, "B: clear result                               ");
}

} // namespace barc::calibration_lift

#endif
