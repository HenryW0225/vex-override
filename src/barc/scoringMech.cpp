#include "barc/scoringMech.hpp"
#include "barc/log.hpp"
#include "pros/misc.hpp"

#include <algorithm>
#include <cmath>

namespace {

// positions
constexpr double CascadeMaxPosition = 1230;

// constants
constexpr double CascadeTolerance = 20;
constexpr double ClawStallRpm = 50;
constexpr double TogglePositionTolerance = 10;
constexpr double ToggleSettledRpm = 15;

// moving up
constexpr int CascadeUpVoltage = 12700;

// moving down
constexpr int CascadeDownVoltage = 11500;
constexpr int CascadeDownRampStep = 200;

} // namespace

namespace barc {

ScoringMech::ScoringMech(pros::Motor &cascadeLeft, pros::Motor &cascadeRight, pros::Motor &activeToggle,
                         pros::Motor &clawMotor, barc::Piston &passiveRollerPiston)
    : cascadeLeft(cascadeLeft), cascadeRight(cascadeRight), activeToggle(activeToggle), clawMotor(clawMotor),
      passiveRollerPiston(passiveRollerPiston) {}

void ScoringMech::initialize() {
  cascadeLeft.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  cascadeLeft.tare_position();
  cascadeRight.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  cascadeRight.tare_position();

  activeToggle.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  clawMotor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);

  if (cascadeTaskHandle == nullptr) {
    cascadeTaskHandle = new pros::Task([this] { cascadeTask(); });
  }

  setPassiveRoller(true);

  if (cascadeTelemetryTaskHandle == nullptr) {
    cascadeTelemetryTaskHandle = new pros::Task([this] { cascadeTelemetryTask(); });
  }
}

void ScoringMech::moveActiveToggle(float voltage) {
  activeToggle.move_voltage(voltage);
}

void ScoringMech::moveActiveToggleRotations(double rotations) {
  activeToggle.move_relative(rotations * 360.0, 200);
}

bool ScoringMech::waitUntilToggleDone(uint32_t timeoutMs) {
  const double target = activeToggle.get_target_position();
  const uint32_t startedAt = pros::millis();
  bool done = false;
  while (true) {
    const uint32_t elapsed = pros::millis() - startedAt;
    const double position = activeToggle.get_position();
    const double rpm = activeToggle.get_actual_velocity();
    done = std::isfinite(target) && std::isfinite(position) && std::isfinite(rpm) &&
           std::fabs(target - position) <= TogglePositionTolerance && std::fabs(rpm) <= ToggleSettledRpm;
    if (done || elapsed >= timeoutMs)
      break;
    pros::delay(std::min<uint32_t>(10, timeoutMs - elapsed));
  }
  moveActiveToggle(0);
  logMessage(INFO, "TOGGLE_WAIT,result=%s,elapsed_ms=%u\n", done ? "DONE" : "TIMEOUT",
             pros::millis() - startedAt);
  return done;
}

void ScoringMech::moveClaw(float voltage) {
  if (voltage == 0) {
    clawMotor.brake();
  } else {
    clawMotor.move_voltage(voltage);
  }
}

double ScoringMech::cascadePosition() { return (cascadeLeft.get_position() + cascadeRight.get_position()) / 2.0; }

void ScoringMech::driveCascade(int voltage) {
  cascadeCommandVoltage.store(voltage);
  cascadeLeft.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
  cascadeRight.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
  cascadeLeft.move_voltage(voltage);
  cascadeRight.move_voltage(voltage);
}

void ScoringMech::holdCascade() {
  cascadeCommandVoltage.store(0);
  cascadeDownRamp = 0;
  cascadeLeft.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  cascadeRight.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  cascadeLeft.brake();
  cascadeRight.brake();
}

void ScoringMech::moveCascadeUp() {
  cascadePositionMode = false;
  if (cascadePosition() >= CascadeMaxPosition) {
    holdCascade();
    activeToggle.move_voltage(0);
    return;
  }
  cascadeDownRamp = 0;
  driveCascade(CascadeUpVoltage);
  activeToggle.move_voltage(-CascadeUpVoltage);
}

void ScoringMech::moveCascadeDown() {
  cascadePositionMode = false;
  if (cascadePosition() <= 0) {
    holdCascade();
    return;
  }
  cascadeDownRamp = std::min(cascadeDownRamp + CascadeDownRampStep, CascadeDownVoltage);
  driveCascade(-cascadeDownRamp);
  activeToggle.brake();
}

void ScoringMech::cascadeRest() {
  cascadePositionMode = false;
  holdCascade();
}

void ScoringMech::moveCascadeTo(int position) {
  cascadeTarget = std::clamp(position, 0, static_cast<int>(CascadeMaxPosition));
  cascadePositionMode = true;
}

void ScoringMech::bumpCascadeUp(int degrees) {
  cascadePositionMode = false;
  cascadeBumpTarget = static_cast<int>(std::min(cascadePosition() + degrees, CascadeMaxPosition));
  cascadeBumpStartedAt = pros::millis();
  cascadeMacroActive = true;
  cascadeBumpMode = true;
}

bool ScoringMech::clawStalled() { return std::fabs(clawMotor.get_actual_velocity()) < ClawStallRpm; }

void ScoringMech::togglePassiveRoller() { passiveRollerPiston.toggle(); }

void ScoringMech::setPassiveRoller(bool value) { passiveRollerPiston.setValue(value); }

void ScoringMech::cascadeTelemetryTask() {
  logMessage(TELEMETRY,
             "CASCADE_CONFIG,up_mV=%d,down_mV=%d,down_step_mV=%d,top_deg=%.1f,"
             "tolerance_deg=%.1f,sample_ms=10,post_motion_ms=300\n",
             CascadeUpVoltage, CascadeDownVoltage, CascadeDownRampStep, CascadeMaxPosition, CascadeTolerance);
  logMessage(TELEMETRY, "CASCADE_PORTS,LEFT=%d,RIGHT=%d,ASSIST=%d\n", cascadeLeft.get_port(), cascadeRight.get_port(),
             activeToggle.get_port());
  uint32_t last = pros::millis();
  uint32_t strokeStart = last, stoppedAt = last;
  int previousDirection = 0, stroke = 0, cycle = 0;
  double startPosition = cascadePosition(), target = 0;
  double minPosition = startPosition, maxPosition = startPosition, maxSkew = 0;
  bool idleReported = false;
  const char *strokeDirection = "NONE";
  while (true) {
    const uint32_t now = pros::millis();
    const double left = cascadeLeft.get_position();
    const double right = cascadeRight.get_position();
    const double average = (left + right) / 2;
    const double skew = right - left;
    const int voltage = cascadeCommandVoltage.load();
    const int assistVoltage = activeToggle.get_voltage();
    const int direction = (voltage > 0) - (voltage < 0);
    const bool positionMode = cascadePositionMode.load();
    const bool bumpMode = cascadeBumpMode.load();
    const int battery = pros::battery::get_voltage();

    if (previousDirection != 0) {
      minPosition = std::min(minPosition, average);
      maxPosition = std::max(maxPosition, average);
      maxSkew = std::max(maxSkew, std::fabs(skew));
    }
    if (direction != previousDirection) {
      if (previousDirection != 0) {
        logMessage(TELEMETRY,
                   "CASCADE_END,cycle=%d,stroke=%d,phase=%s,t_ms=%u,sampled_powered_ms=%u,"
                   "start_deg=%.1f,end_deg=%.1f,travel_deg=%.1f,target_deg=%.1f,"
                   "min_deg=%.1f,max_deg=%.1f,max_abs_skew_deg=%.1f,battery_mV=%d\n",
                   cycle, stroke, strokeDirection, now, now - strokeStart, startPosition, average,
                   average - startPosition, target, minPosition, maxPosition, maxSkew, battery);
        stoppedAt = now;
      }
      if (direction != 0) {
        ++stroke;
        if (direction > 0 || cycle == 0)
          ++cycle;
        strokeStart = now;
        startPosition = minPosition = maxPosition = average;
        maxSkew = std::fabs(skew);
        strokeDirection = direction > 0 ? "UP" : "DOWN";
        target = positionMode    ? cascadeTarget.load()
                 : bumpMode      ? cascadeBumpTarget.load()
                 : direction > 0 ? CascadeMaxPosition
                                 : 0;
        logMessage(TELEMETRY,
                   "CASCADE_START,cycle=%d,stroke=%d,phase=%s,t_ms=%u,start_deg=%.1f,"
                   "target_deg=%.1f,battery_mV=%d\n",
                   cycle, stroke, strokeDirection, now, average, target, battery);
      }
      previousDirection = direction;
      idleReported = false;
    }

    // Continue 10 ms samples after stopping to show endpoint bounce and hold current.
    // Suppress repeated static idle rows; this observer never commands the motors.
    // Reported voltage may also reflect backdriving; it is not a commanded voltage.
    const bool assistActive = std::abs(assistVoltage) > 1000;
    const bool postMotion = stroke != 0 && now - stoppedAt <= 300;
    const bool logSample = direction != 0 || assistActive || postMotion;
    if (logSample) {
      const char *phase = direction > 0 ? "UP" : direction < 0 ? "DOWN"
                         : postMotion ? "HOLD" : "MOTOR_ACTIVITY";
      const char *control = positionMode ? "POSITION" : bumpMode ? "BUMP" : "MANUAL";
      logMessage(TELEMETRY,
                 "CASCADE_SAMPLE,cycle=%d,stroke=%d,phase=%s,last_motion=%s,t_ms=%u,"
                 "stroke_ms=%u,control=%s,cascade_cmd_mV=%d,target_deg=%.1f,pos_deg=%.1f,error_deg=%.1f,"
                 "skew_deg=%.1f,battery_mV=%d,battery_mA=%d,battery_temp_C=%.1f\n",
                 cycle, stroke, phase, strokeDirection, now, now - strokeStart, control, voltage, target, average,
                 target - average, skew, battery, pros::battery::get_current(), pros::battery::get_temperature());
      pros::Motor *motors[] = {&cascadeLeft, &cascadeRight, &activeToggle};
      const char *names[] = {"LEFT", "RIGHT", "ASSIST"};
      for (int i = 0; i < 3; ++i) {
        const auto &motor = *motors[i];
        const auto brake = motor.get_brake_mode();
        logMessage(TELEMETRY,
                   "CASCADE_MOTOR,stroke=%d,phase=%s,t_ms=%u,id=%s,deg=%.1f,"
                   "rpm=%.1f,mA=%d,mV=%d,W=%.3f,Nm=%.3f,eff_pct=%.1f,temp_C=%.1f,"
                   "fault=0x%x,flags=0x%x,brake=%s\n",
                   stroke, phase, now, names[i], motor.get_position(), motor.get_actual_velocity(),
                   motor.get_current_draw(), motor.get_voltage(), motor.get_power(), motor.get_torque(),
                   motor.get_efficiency(), motor.get_temperature(), motor.get_faults(), motor.get_flags(),
                   brake == pros::MotorBrake::hold    ? "HOLD"
                   : brake == pros::MotorBrake::brake ? "BRAKE"
                   : brake == pros::MotorBrake::coast ? "COAST"
                                                      : "INVALID");
      }
      idleReported = false;
    } else if (!idleReported) {
      logMessage(TELEMETRY,
                 "CASCADE_IDLE,cycle=%d,stroke=%d,last_motion=%s,t_ms=%u,pos_deg=%.1f,"
                 "skew_deg=%.1f,battery_mV=%d\n",
                 cycle, stroke, strokeDirection, now, average, skew, battery);
      idleReported = true;
    }
    pros::c::task_delay_until(&last, 10);
  }
}

void ScoringMech::cascadeTask() {
  while (true) {
    if (cascadeBumpMode) {
      if (cascadePosition() >= cascadeBumpTarget || pros::millis() - cascadeBumpStartedAt.load() >= 500) {
        holdCascade();
        cascadeBumpMode = false;
        cascadeMacroActive = false;
      } else {
        cascadeDownRamp = 0;
        driveCascade(CascadeUpVoltage);
      }
    } else if (cascadePositionMode) {
      double error = cascadeTarget - cascadePosition();
      if (std::fabs(error) <= CascadeTolerance) {
        holdCascade();
        activeToggle.move_voltage(0);
        // Finish this move; main-motor HOLD remains active without background corrections.
        cascadePositionMode = false;
        cascadeMacroActive = false;
      } else if (error > 0) {
        cascadeDownRamp = 0;
        driveCascade(CascadeUpVoltage);
        activeToggle.move_voltage(-CascadeUpVoltage);
      } else {
        cascadeDownRamp = std::min(cascadeDownRamp + CascadeDownRampStep, CascadeDownVoltage);
        driveCascade(-cascadeDownRamp);
        activeToggle.brake(); // COAST, matching manual descent.
      }
    }
    pros::delay(10);
  }
}

} // namespace barc
