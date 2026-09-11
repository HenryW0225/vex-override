#include "barc/calibrationDriveTest.hpp"

#if CALIBRATION_BUILD

#include "barc/log.hpp"
#include "pros/rtos.hpp"
#include "pros/screen.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace barc::calibration_drive_test {
namespace {

constexpr std::uint32_t averageStartMs = 1000;
constexpr std::uint32_t sampleIntervalMs = 100;
constexpr std::uint32_t telemetryIntervalMs = 1000;
constexpr std::uint32_t screenIntervalMs = 250;
constexpr int phaseCount = 4;
constexpr double maximumTemperature = 55;
constexpr double sideRpmDifferenceLimitPct = 5;
constexpr double sideCurrentDifferenceLimitPct = 20;
constexpr double sideCurrentDifferenceLimitMa = 250;
constexpr double sideCoastDifferenceLimitPct = 20;
constexpr double motorRpmDifferenceLimitPct = 5;
constexpr double motorCurrentDifferenceLimitPct = 50;
constexpr double motorCurrentDifferenceLimitMa = 150;
constexpr double coastStopWheelRpm = 10;
constexpr int coastStopConfirmCycles = 3;
constexpr int faultConfirmSamples = 5;
constexpr std::array<std::uint32_t, 4> faultBits{
    pros::E_MOTOR_FAULT_MOTOR_OVER_TEMP,
    pros::E_MOTOR_FAULT_DRIVER_FAULT,
    pros::E_MOTOR_FAULT_OVER_CURRENT,
    pros::E_MOTOR_FAULT_DRV_OVER_CURRENT,
};

enum class MotorSet { SMALL_5W, LARGE_11W };

struct PhaseSpec {
  MotorSet motorSet;
  int directionIndex;
  std::uint32_t runTimeMs;
  std::uint32_t coastTimeMs;
  bool reportCoast;
};

constexpr std::array<PhaseSpec, phaseCount> phaseSpecs{{
    {MotorSet::SMALL_5W, 0, smallMotorPhaseTimeMs, smallMotorCoastTimeMs, false},
    {MotorSet::SMALL_5W, 1, smallMotorPhaseTimeMs, 0, false},
    {MotorSet::LARGE_11W, 0, largeMotorPhaseTimeMs, largeMotorCoastTimeMs, true},
    {MotorSet::LARGE_11W, 1, largeMotorPhaseTimeMs, 0, false},
}};

const char *motorSetName(MotorSet motorSet) {
  return motorSet == MotorSet::SMALL_5W ? "5.5W" : "11W";
}

bool motorIsActive(MotorSet motorSet, int index) {
  const bool smallMotor = index == 2 || index == 5;
  return motorSet == MotorSet::SMALL_5W ? smallMotor : !smallMotor;
}

const char *motorName(int index) {
  static const char *names[] = {"L1", "L2", "L3", "R1", "R2", "R3"};
  return names[index];
}

const char *motorFaultName(std::uint32_t faults) {
  if (faults == pros::E_MOTOR_FAULT_NO_FAULTS)
    return "NONE";
  if (faults & pros::E_MOTOR_FAULT_MOTOR_OVER_TEMP)
    return "HOT";
  if ((faults & pros::E_MOTOR_FAULT_OVER_CURRENT) &&
      (faults & pros::E_MOTOR_FAULT_DRIVER_FAULT))
    return "CURRENT+DRIVER";
  if (faults & pros::E_MOTOR_FAULT_OVER_CURRENT)
    return "CURRENT";
  if (faults & pros::E_MOTOR_FAULT_DRV_OVER_CURRENT)
    return "DRV_CURRENT";
  if (faults & pros::E_MOTOR_FAULT_DRIVER_FAULT)
    return "DRIVER";
  return "UNKNOWN";
}

} // namespace

void run(pros::Controller &controller, pros::MotorGroup &leftDrive, pros::MotorGroup &rightDrive) {
  struct Reading {
    int port = 0;
    double rpm = 0;
    double normalizedSpeed = 0;
    double wheelRpm = 0;
    int current = 0;
    int voltage = 0;
    double electricalInput = 0;
    double power = 0;
    double torque = 0;
    double wheelTorque = 0;
    double efficiency = 0;
    double temperature = 0;
    std::uint32_t faults = 0;
  };
  struct Stats {
    int samples = 0;
    double rpm = 0;
    double normalizedSpeed = 0;
    double wheelRpm = 0;
    double current = 0;
    double voltage = 0;
    double electricalInput = 0;
    double power = 0;
    double torque = 0;
    double wheelTorque = 0;
    double efficiency = 0;
    double startTemperature = 0;
    double endTemperature = 0;
    double maximumTemperature = 0;
    int maximumCurrent = 0;
    std::uint32_t observedFaults = 0;
    std::uint32_t faults = 0;
    std::array<int, faultBits.size()> consecutiveFaultSamples{};
  };
  struct MotorReport {
    int port = 0;
    int detectedRpm = 0;
    int poweredPhases = 0;
    double current = 0;
    double electricalInput = 0;
    double power = 0;
    double maximumSpeedError = 0;
    int maximumCurrent = 0;
    double startTemperature = 0;
    double endTemperature = 0;
    double maximumTemperature = 0;
    std::uint32_t faults = 0;
  };
  struct PhaseReport {
    bool valid = false;
    MotorSet motorSet = MotorSet::LARGE_11W;
    int targetPercent = 0;
    int directionIndex = 0;
    std::array<bool, 6> active{};
    std::array<double, 6> rpm{};
    std::array<double, 6> wheelRpm{};
    std::array<double, 6> current{};
    std::array<double, 6> power{};
    std::array<std::uint32_t, 6> faults{};
    double sideWheelRpm[2] = {0, 0};
    double sideCurrent[2] = {0, 0};
    std::uint32_t sideCoastMs[2] = {largeMotorCoastTimeMs, largeMotorCoastTimeMs};
  };

  // The external gearing makes 600 RPM from an 11W motor equivalent to
  // 200 RPM from a 5.5W motor at the wheels.
  const char *directionNames[2] = {"FORWARD", "REVERSE"};

  std::array<pros::Motor, 6> driveMotors{
      pros::Motor(leftDrive.get_port(0)), pros::Motor(leftDrive.get_port(1)), pros::Motor(leftDrive.get_port(2)),
      pros::Motor(rightDrive.get_port(0)), pros::Motor(rightDrive.get_port(1)), pros::Motor(rightDrive.get_port(2))};

  const auto readMotor = [&](int index) {
    pros::MotorGroup &motors = index < 3 ? leftDrive : rightDrive;
    const int motorIndex = index < 3 ? index : index - 3;
    const bool smallMotor = index == 2 || index == 5;
    const int current = motors.get_current_draw(motorIndex);
    const int voltage = motors.get_voltage(motorIndex);
    const double rpm = std::fabs(motors.get_actual_velocity(motorIndex));
    const double torque = std::fabs(motors.get_torque(motorIndex));
    return Reading{std::abs(int(motors.get_port(motorIndex))),
                   rpm,
                   rpm / (smallMotor ? 200.0 : 600.0) * 100.0,
                   rpm * (smallMotor ? 2.25 : 0.75),
                   current,
                   voltage,
                   std::fabs(double(voltage) * current) / 1000000.0,
                   std::fabs(motors.get_power(motorIndex)),
                   torque,
                   torque * (smallMotor ? 4.0 / 9.0 : 4.0 / 3.0),
                   motors.get_efficiency(motorIndex),
                   motors.get_temperature(motorIndex),
                   motors.get_faults(motorIndex)};
  };
  const auto stopDrive = [&]() {
    for (pros::Motor &motor : driveMotors) {
      motor.brake();
    }
  };
  const auto commandDrive = [&](MotorSet motorSet, int direction) {
    for (int i = 0; i < 6; ++i) {
      if (motorIsActive(motorSet, i))
        driveMotors[i].move_voltage(direction * commandVoltageMv);
      else
        driveMotors[i].brake();
    }
  };
  const auto differencePercent = [](double first, double second) {
    const double average = (std::fabs(first) + std::fabs(second)) / 2.0;
    return average > 0.001 ? std::fabs(first - second) / average * 100.0 : 0.0;
  };
  const auto drawScreenFrame = [](const char *title, const char *phase, const char *state,
                                  std::uint32_t stateColor) {
    pros::screen::erase();
    pros::screen::set_pen(0x00FFFFFF);
    pros::screen::print(pros::E_TEXT_SMALL, 4, 3, "%s", title);
    pros::screen::print(pros::E_TEXT_SMALL, 260, 3, "%s", phase);
    pros::screen::set_pen(stateColor);
    pros::screen::print(pros::E_TEXT_SMALL, 410, 3, "%s", state);
    pros::screen::set_pen(0x00FFFFFF);
    pros::screen::draw_line(3, 20, 476, 20);
    pros::screen::draw_line(239, 22, 239, 85);
    pros::screen::draw_line(3, 87, 476, 87);
    pros::screen::draw_line(3, 155, 476, 155);
  };
  const auto drawRunningScreen = [&](int phase, MotorSet motorSet, int directionIndex,
                                     std::uint32_t runTimeMs,
                                     const std::array<Reading, 6> &readings,
                                     std::uint32_t elapsed) {
    char phaseText[24];
    std::snprintf(phaseText, sizeof(phaseText), "%d/%d %s %s", phase, phaseCount,
                  motorSetName(motorSet),
                  directionIndex == 0 ? "FWD" : "REV");
    drawScreenFrame("DRIVEBASE TEST", phaseText, "RUN", 0x0000FF00);

    double sideWheelRpm[2] = {0, 0};
    int sideCurrent[2] = {0, 0};
    for (int side = 0; side < 2; ++side) {
      int activeMotors = 0;
      for (int motor = 0; motor < 3; ++motor) {
        const int index = side * 3 + motor;
        if (!motorIsActive(motorSet, index))
          continue;
        const Reading &reading = readings[index];
        sideWheelRpm[side] += reading.wheelRpm;
        sideCurrent[side] += reading.current;
        ++activeMotors;
      }
      if (activeMotors > 0)
        sideWheelRpm[side] /= activeMotors;
    }

    pros::screen::print(pros::E_TEXT_SMALL, 4, 25, "LEFT SIDE");
    pros::screen::print(pros::E_TEXT_SMALL, 246, 25, "RIGHT SIDE");
    pros::screen::print(pros::E_TEXT_SMALL, 4, 41, "Wheel RPM %4.0f", sideWheelRpm[0]);
    pros::screen::print(pros::E_TEXT_SMALL, 246, 41, "Wheel RPM %4.0f", sideWheelRpm[1]);
    pros::screen::print(pros::E_TEXT_SMALL, 4, 57, "Current  %4.2fA", sideCurrent[0] / 1000.0);
    pros::screen::print(pros::E_TEXT_SMALL, 246, 57, "Current  %4.2fA", sideCurrent[1] / 1000.0);
    pros::screen::print(pros::E_TEXT_SMALL, 4, 73, "Elapsed  %4.1fs", elapsed / 1000.0);
    pros::screen::print(pros::E_TEXT_SMALL, 246, 73, "X: ABORT");

    pros::screen::print(pros::E_TEXT_SMALL, 4, 92, "MOTOR PAIRS       ACTUAL RPM       CURRENT");
    for (int pair = 0; pair < 3; ++pair) {
      const Reading &left = readings[pair];
      const Reading &right = readings[pair + 3];
      if (motorIsActive(motorSet, pair)) {
        pros::screen::print(pros::E_TEXT_SMALL, 4, 108 + pair * 15,
                            "L%d/R%d          %3.0f/%-3.0f         %.2f/%.2fA",
                            pair + 1, pair + 1, left.rpm, right.rpm,
                            left.current / 1000.0, right.current / 1000.0);
      } else {
        pros::screen::print(pros::E_TEXT_SMALL, 4, 108 + pair * 15,
                            "L%d/R%d          COAST", pair + 1, pair + 1);
      }
    }
    pros::screen::print(pros::E_TEXT_SMALL, 4, 162, "STATUS: COLLECTING DATA");

    pros::screen::draw_rect(4, 188, 475, 202);
    const int progress =
        std::min(469, int((phase - 1 + elapsed / double(runTimeMs)) / phaseCount * 469));
    if (progress > 2) {
      pros::screen::set_pen(0x0000AAFF);
      pros::screen::fill_rect(6, 190, 6 + progress, 200);
      pros::screen::set_pen(0x00FFFFFF);
    }
  };
  const auto drawCoastingScreen = [&](int phase, MotorSet motorSet, int directionIndex,
                                      const std::array<Reading, 6> &readings,
                                      const std::uint32_t coastTimes[2], const bool sideStopped[2]) {
    char phaseText[24];
    std::snprintf(phaseText, sizeof(phaseText), "%d/%d %s %s", phase, phaseCount,
                  motorSetName(motorSet),
                  directionIndex == 0 ? "FWD" : "REV");
    drawScreenFrame("DRIVEBASE TEST", phaseText, "COAST", 0x00FFFF00);

    double sideWheelRpm[2] = {0, 0};
    for (int side = 0; side < 2; ++side) {
      for (int motor = 0; motor < 3; ++motor)
        sideWheelRpm[side] += readings[side * 3 + motor].wheelRpm / 3.0;
    }

    pros::screen::print(pros::E_TEXT_SMALL, 4, 25, "LEFT SIDE");
    pros::screen::print(pros::E_TEXT_SMALL, 246, 25, "RIGHT SIDE");
    pros::screen::print(pros::E_TEXT_SMALL, 4, 41, "RPM NOW   %4.0f", sideWheelRpm[0]);
    pros::screen::print(pros::E_TEXT_SMALL, 246, 41, "RPM NOW   %4.0f", sideWheelRpm[1]);
    pros::screen::print(pros::E_TEXT_SMALL, 4, 57, sideStopped[0] ? "STOP TIME %4ums" : "STOP TIME  ---", coastTimes[0]);
    pros::screen::print(pros::E_TEXT_SMALL, 246, 57, sideStopped[1] ? "STOP TIME %4ums" : "STOP TIME  ---", coastTimes[1]);
    pros::screen::print(pros::E_TEXT_SMALL, 4, 73, "Motors are commanded COAST");
    pros::screen::print(pros::E_TEXT_SMALL, 246, 73, "X: ABORT");

    pros::screen::print(pros::E_TEXT_SMALL, 4, 92, "MOTOR PAIRS       ACTUAL RPM");
    for (int pair = 0; pair < 3; ++pair) {
      pros::screen::print(pros::E_TEXT_SMALL, 4, 108 + pair * 15, "L%d/R%d              %3.0f/%-3.0f",
                          pair + 1, pair + 1, readings[pair].rpm, readings[pair + 3].rpm);
    }
    pros::screen::print(pros::E_TEXT_SMALL, 4, 162, "STATUS: MEASURING COAST TIME");
  };

  const std::uint32_t start = pros::millis();
  const char *result = "COMPLETE";
  bool stopped = false;
  int failureMotor = -1;
  int phaseNumber = 0;
  std::array<MotorReport, 6> motorReports{};
  std::array<PhaseReport, phaseCount> phaseReports{};
  std::uint32_t measuredCoastTimes[2] = {largeMotorCoastTimeMs, largeMotorCoastTimeMs};
  bool coastMeasured = false;

  const auto gearsetRpm = [](pros::MotorGears gearset) {
    if (gearset == pros::MotorGears::red)
      return 100;
    if (gearset == pros::MotorGears::green)
      return 200;
    if (gearset == pros::MotorGears::blue)
      return 600;
    return 0;
  };

  for (int i = 0; i < 6; ++i) {
    const Reading reading = readMotor(i);
    motorReports[i].port = reading.port;
    motorReports[i].detectedRpm = gearsetRpm(driveMotors[i].get_gearing());
    motorReports[i].startTemperature = reading.temperature;
    motorReports[i].endTemperature = reading.temperature;
    motorReports[i].maximumTemperature = reading.temperature;
  }

  pros::screen::erase();
  logMessage(DEBUG,
             "DRIVE_TEST_START,time_ms=%u,phases=%d,command_mV=%d,average_after_ms=%u,"
             "5W_phase_ms=%u,5W_coast_ms=%u,11W_phase_ms=%u,11W_coast_ms=%u,battery_mV=%d\n",
             start, phaseCount, commandVoltageMv, averageStartMs,
             smallMotorPhaseTimeMs, smallMotorCoastTimeMs,
             largeMotorPhaseTimeMs, largeMotorCoastTimeMs,
             pros::battery::get_voltage());

  for (const PhaseSpec &spec : phaseSpecs) {
    if (stopped)
      break;

    ++phaseNumber;
    const int direction = spec.directionIndex == 0 ? 1 : -1;
    const int expected11W = 600;
    const int expected5W = 200;
    std::array<Stats, 6> stats{};
    std::array<Reading, 6> readings{};

    for (int i = 0; i < 6; ++i) {
      readings[i] = readMotor(i);
      stats[i].startTemperature = readings[i].temperature;
      stats[i].endTemperature = readings[i].temperature;
      stats[i].maximumTemperature = readings[i].temperature;
    }

    const std::uint32_t phaseStart = pros::millis();
    std::uint32_t lastSample = 0;
    std::uint32_t lastLog = 0;
    std::uint32_t lastScreen = 0;
    logMessage(DEBUG,
               "DRIVE_PHASE_START,phase=%d,group=%s,direction=%s,command_mV=%d,"
               "expected_11W_rpm=%d,expected_5W_rpm=%d,run_ms=%u,battery_mV=%d\n",
               phaseNumber, motorSetName(spec.motorSet), directionNames[spec.directionIndex],
               direction * commandVoltageMv, expected11W, expected5W, spec.runTimeMs,
               pros::battery::get_voltage());
    commandDrive(spec.motorSet, direction);

    while (pros::millis() - phaseStart < spec.runTimeMs) {
      const std::uint32_t now = pros::millis();
      const std::uint32_t phaseElapsed = now - phaseStart;
      if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_X)) {
        result = "ABORTED";
        stopped = true;
        break;
      }

      if (now - lastSample >= sampleIntervalMs) {
        const bool writeTelemetry = now - lastLog >= telemetryIntervalMs;
        for (int i = 0; i < 6; ++i) {
          readings[i] = readMotor(i);
          const Reading &r = readings[i];

          if (r.temperature >= maximumTemperature) {
            result = "OVER_TEMPERATURE";
            failureMotor = i;
            stopped = true;
          }

          if (!motorIsActive(spec.motorSet, i))
            continue;

          Stats &s = stats[i];
          s.maximumCurrent = std::max(s.maximumCurrent, r.current);
          s.maximumTemperature = std::max(s.maximumTemperature, r.temperature);
          s.observedFaults |= r.faults;

          if (phaseElapsed >= averageStartMs) {
            for (std::size_t faultIndex = 0; faultIndex < faultBits.size(); ++faultIndex) {
              if (r.faults & faultBits[faultIndex]) {
                ++s.consecutiveFaultSamples[faultIndex];
                if (s.consecutiveFaultSamples[faultIndex] >= faultConfirmSamples)
                  s.faults |= faultBits[faultIndex];
              } else {
                s.consecutiveFaultSamples[faultIndex] = 0;
              }
            }

            ++s.samples;
            s.rpm += r.rpm;
            s.normalizedSpeed += r.normalizedSpeed;
            s.wheelRpm += r.wheelRpm;
            s.current += r.current;
            s.voltage += std::fabs(r.voltage);
            s.electricalInput += r.electricalInput;
            s.power += r.power;
            s.torque += r.torque;
            s.wheelTorque += r.wheelTorque;
            s.efficiency += r.efficiency;
            s.endTemperature = r.temperature;
          }

          if (writeTelemetry) {
            logMessage(
                TELEMETRY,
                "DRIVE_TEST_DATA,%u,%d,%s,%s,%d,%d,%d,%u,%s,%d,%.1f,%.1f,%.1f,%d,%d,%.2f,%.2f,"
                "%.3f,%.3f,%.1f,%.1f,%u\n",
                now, phaseNumber, motorSetName(spec.motorSet),
                directionNames[spec.directionIndex], direction * commandVoltageMv,
                expected11W, expected5W, phaseElapsed, motorName(i), r.port, r.rpm,
                r.normalizedSpeed, r.wheelRpm, r.current, r.voltage, r.electricalInput,
                r.power, r.torque, r.wheelTorque, r.efficiency, r.temperature, r.faults);
          }
        }
        lastSample = now;
        if (writeTelemetry)
          lastLog = now;
      }

      if (now - lastScreen >= screenIntervalMs) {
        drawRunningScreen(phaseNumber, spec.motorSet, spec.directionIndex,
                          spec.runTimeMs, readings, phaseElapsed);
        lastScreen = now;
      }
      if (stopped)
        break;
      pros::delay(10);
    }

    stopDrive();
    double current11W = 0;
    double current5W = 0;
    double electrical11W = 0;
    double electrical5W = 0;
    double power11W = 0;
    double power5W = 0;
    double phaseMaximumTemperature = 0;
    double phaseWheelRpm = 0;
    int activeMotorCount = 0;
    for (int i = 0; i < 6; ++i) {
      if (!motorIsActive(spec.motorSet, i))
        continue;
      const Stats &s = stats[i];
      const double samples = s.samples == 0 ? 1 : s.samples;
      phaseWheelRpm += s.wheelRpm / samples;
      ++activeMotorCount;
    }
    if (activeMotorCount > 0)
      phaseWheelRpm /= activeMotorCount;

    PhaseReport &phaseReport = phaseReports[phaseNumber - 1];
    phaseReport.valid = true;
    phaseReport.motorSet = spec.motorSet;
    phaseReport.targetPercent = 100;
    phaseReport.directionIndex = spec.directionIndex;
    int activeSideMotors[2] = {0, 0};

    for (int i = 0; i < 6; ++i) {
      if (!motorIsActive(spec.motorSet, i))
        continue;

      const Stats &s = stats[i];
      const double samples = s.samples == 0 ? 1 : s.samples;
      const bool smallMotor = i == 2 || i == 5;
      const int side = i < 3 ? 0 : 1;
      const double averageRpm = s.rpm / samples;
      const double averageWheelRpm = s.wheelRpm / samples;
      const double averageCurrent = s.current / samples;
      const double averageElectrical = s.electricalInput / samples;
      const double averagePower = s.power / samples;
      phaseReport.active[i] = true;
      phaseReport.rpm[i] = averageRpm;
      phaseReport.wheelRpm[i] = averageWheelRpm;
      phaseReport.current[i] = averageCurrent;
      phaseReport.power[i] = averagePower;
      phaseReport.faults[i] = s.faults;
      phaseReport.sideWheelRpm[side] += averageWheelRpm;
      phaseReport.sideCurrent[side] += averageCurrent;
      ++activeSideMotors[side];
      if (smallMotor) {
        current5W += averageCurrent;
        electrical5W += averageElectrical;
        power5W += averagePower;
      } else {
        current11W += averageCurrent;
        electrical11W += averageElectrical;
        power11W += averagePower;
      }
      phaseMaximumTemperature = std::max(phaseMaximumTemperature, s.maximumTemperature);

      MotorReport &report = motorReports[i];
      ++report.poweredPhases;
      report.current += averageCurrent;
      report.electricalInput += averageElectrical;
      report.power += averagePower;
      if (phaseWheelRpm > 1) {
        report.maximumSpeedError =
            std::max(report.maximumSpeedError,
                     std::fabs(averageWheelRpm - phaseWheelRpm) / phaseWheelRpm * 100.0);
      }
      report.maximumCurrent = std::max(report.maximumCurrent, s.maximumCurrent);
      report.endTemperature = s.endTemperature;
      report.maximumTemperature = std::max(report.maximumTemperature, s.maximumTemperature);
      report.faults |= s.faults;

      logMessage(
          TELEMETRY,
          "DRIVE_PHASE_RESULT,phase=%d,group=%s,direction=%s,command_mV=%d,motor=%s,port=%d,"
          "samples=%d,avg_rpm=%.1f,avg_normalized_speed_pct=%.1f,avg_wheel_rpm=%.1f,"
          "avg_current_mA=%.0f,max_current_mA=%d,avg_voltage_mV=%.0f,avg_electrical_input_W=%.2f,"
          "avg_power_W=%.2f,avg_torque_Nm=%.3f,avg_wheel_torque_Nm=%.3f,avg_efficiency_pct=%.1f,"
          "start_temp_C=%.1f,end_temp_C=%.1f,max_temp_C=%.1f,faults=%u,observed_faults=%u\n",
          phaseNumber, motorSetName(spec.motorSet), directionNames[spec.directionIndex],
          direction * commandVoltageMv, motorName(i), readings[i].port, s.samples,
          averageRpm, s.normalizedSpeed / samples, s.wheelRpm / samples, averageCurrent,
          s.maximumCurrent, s.voltage / samples, averageElectrical, averagePower,
          s.torque / samples, s.wheelTorque / samples, s.efficiency / samples,
          s.startTemperature, s.endTemperature, s.maximumTemperature,
          s.faults, s.observedFaults);
    }

    for (int side = 0; side < 2; ++side) {
      if (activeSideMotors[side] > 0)
        phaseReport.sideWheelRpm[side] /= activeSideMotors[side];
    }

    const double totalPower = power11W + power5W;
    logMessage(
        TELEMETRY,
        "DRIVE_PHASE_SUMMARY,phase=%d,group=%s,direction=%s,command_mV=%d,"
        "current_11W_mA=%.0f,current_5W_mA=%.0f,electrical_11W_W=%.2f,electrical_5W_W=%.2f,"
        "power_11W_W=%.2f,power_5W_W=%.2f,power_5W_share_pct=%.1f,max_temp_C=%.1f,battery_mV=%d\n",
        phaseNumber, motorSetName(spec.motorSet), directionNames[spec.directionIndex],
        direction * commandVoltageMv, current11W, current5W, electrical11W, electrical5W,
        power11W, power5W, totalPower > 0.01 ? power5W / totalPower * 100.0 : 0.0,
        phaseMaximumTemperature, pros::battery::get_voltage());
    logMessage(DEBUG, "DRIVE_PHASE_STOP,phase=%d,group=%s,direction=%s,reason=%s\n",
               phaseNumber, motorSetName(spec.motorSet), directionNames[spec.directionIndex],
               stopped ? result : "COMPLETE");

    if (!stopped && spec.coastTimeMs > 0) {
      const std::uint32_t coastStart = pros::millis();
      std::uint32_t coastTimes[2] = {spec.coastTimeMs, spec.coastTimeMs};
      bool sideStopped[2] = {false, false};
      int stoppedCycles[2] = {0, 0};
      std::uint32_t lastCoastScreen = 0;
      while (pros::millis() - coastStart < spec.coastTimeMs) {
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_X)) {
          result = "ABORTED";
          stopped = true;
          break;
        }

        const std::uint32_t coastElapsed = pros::millis() - coastStart;
        for (int i = 0; i < 6; ++i)
          readings[i] = readMotor(i);

        for (int side = 0; side < 2; ++side) {
          bool slow = true;
          for (int motor = 0; motor < 3; ++motor) {
            const int index = side * 3 + motor;
            if (motorIsActive(spec.motorSet, index))
              slow &= readings[index].wheelRpm <= coastStopWheelRpm;
          }
          stoppedCycles[side] = slow ? stoppedCycles[side] + 1 : 0;
          if (!sideStopped[side] && stoppedCycles[side] >= coastStopConfirmCycles) {
            sideStopped[side] = true;
            coastTimes[side] = coastElapsed;
          }
        }

        if (coastElapsed - lastCoastScreen >= screenIntervalMs || lastCoastScreen == 0) {
          drawCoastingScreen(phaseNumber, spec.motorSet, spec.directionIndex,
                              readings, coastTimes, sideStopped);
          lastCoastScreen = coastElapsed;
        }
        pros::delay(10);
      }

      if (spec.reportCoast) {
        measuredCoastTimes[0] = coastTimes[0];
        measuredCoastTimes[1] = coastTimes[1];
        coastMeasured = true;
        logMessage(TELEMETRY,
                   "DRIVE_COAST_RESULT,phase=%d,group=%s,direction=%s,left_stop_ms=%u,right_stop_ms=%u\n",
                   phaseNumber, motorSetName(spec.motorSet),
                   directionNames[spec.directionIndex], measuredCoastTimes[0],
                   measuredCoastTimes[1]);
      }
    }
  }

  stopDrive();
  if (coastMeasured) {
    for (PhaseReport &phase : phaseReports) {
      if (!phase.valid || phase.motorSet != MotorSet::LARGE_11W)
        continue;
      phase.sideCoastMs[0] = measuredCoastTimes[0];
      phase.sideCoastMs[1] = measuredCoastTimes[1];
    }
  }

  logMessage(INFO, "\nDRIVE MOTOR STATUS - %s\n", result);
  logMessage(INFO,
             "Motor Port Type Gear Status SpeedErr AvgCurrent PeakCurrent InputW OutputW TempRise MaxTemp RawFlag\n");
  for (int i = 0; i < 6; ++i) {
    const MotorReport &report = motorReports[i];
    const double phases = report.poweredPhases == 0 ? 1 : report.poweredPhases;
    const int expectedRpm = (i == 2 || i == 5) ? 200 : 600;
    const bool gearingCorrect = report.detectedRpm == expectedRpm;
    const bool performanceHealthy = gearingCorrect &&
                                    report.maximumSpeedError <= 5.0 &&
                                    report.maximumTemperature < maximumTemperature;
    const char *motorStatus = !gearingCorrect
                                  ? "CONFIG"
                                  : !performanceHealthy ? "CHECK" : "OK";
    logMessage(INFO, "%-5s %4d %-4s %4d %-6s %7.1f%% %8.2fA %9.2fA %6.2f %7.2f %+7.1fC %6.1fC %s\n",
               motorName(i), report.port, (i == 2 || i == 5) ? "5.5W" : "11W",
               report.detectedRpm, motorStatus,
               report.maximumSpeedError,
               report.current / phases / 1000.0, report.maximumCurrent / 1000.0,
               report.electricalInput / phases, report.power / phases,
               report.endTemperature - report.startTemperature, report.maximumTemperature,
               motorFaultName(report.faults));
  }
  logMessage(INFO, "SpeedErr is the largest wheel-speed difference within that motor's powered group.\n");
  logMessage(INFO, "AvgCurrent/InputW/OutputW use only phases where that motor was powered.\n\n");

  logMessage(DEBUG, "DRIVE_TEST_STOP,time_ms=%u,reason=%s,elapsed_ms=%u,battery_mV=%d\n", pros::millis(), result,
             pros::millis() - start, pros::battery::get_voltage());

  const PhaseReport &smallForward = phaseReports[0];
  const PhaseReport &smallReverse = phaseReports[1];
  const PhaseReport &largeForward = phaseReports[2];
  const PhaseReport &largeReverse = phaseReports[3];

  const auto repeatedSlowSide = [&](const PhaseReport &forward,
                                    const PhaseReport &reverse) {
    if (!forward.valid || !reverse.valid)
      return -1;
    if (differencePercent(forward.sideWheelRpm[0], forward.sideWheelRpm[1]) <=
            sideRpmDifferenceLimitPct ||
        differencePercent(reverse.sideWheelRpm[0], reverse.sideWheelRpm[1]) <=
            sideRpmDifferenceLimitPct)
      return -1;
    const int forwardSlow = forward.sideWheelRpm[0] < forward.sideWheelRpm[1] ? 0 : 1;
    const int reverseSlow = reverse.sideWheelRpm[0] < reverse.sideWheelRpm[1] ? 0 : 1;
    return forwardSlow == reverseSlow ? forwardSlow : -1;
  };
  const auto repeatedHighCurrentSide = [&](const PhaseReport &forward,
                                           const PhaseReport &reverse) {
    if (!forward.valid || !reverse.valid)
      return -1;
    const auto highSide = [&](const PhaseReport &phase) {
      const double differenceMa =
          std::fabs(phase.sideCurrent[0] - phase.sideCurrent[1]);
      if (differenceMa <= sideCurrentDifferenceLimitMa ||
          differencePercent(phase.sideCurrent[0], phase.sideCurrent[1]) <=
              sideCurrentDifferenceLimitPct)
        return -1;
      return phase.sideCurrent[0] > phase.sideCurrent[1] ? 0 : 1;
    };
    const int forwardHigh = highSide(forward);
    const int reverseHigh = highSide(reverse);
    return forwardHigh >= 0 && forwardHigh == reverseHigh ? forwardHigh : -1;
  };

  double sideRpm[2] = {0, 0};
  double sideCurrent[2] = {0, 0};
  for (int side = 0; side < 2; ++side) {
    sideRpm[side] = (largeForward.sideWheelRpm[side] +
                     largeReverse.sideWheelRpm[side]) /
                    2.0;
    sideCurrent[side] = (largeForward.sideCurrent[side] +
                         largeReverse.sideCurrent[side]) /
                        2.0;
  }

  std::array<double, 6> displayRpm{};
  std::array<double, 6> displayCurrent{};
  for (int i = 0; i < 6; ++i) {
    const PhaseReport &forward = motorIsActive(MotorSet::SMALL_5W, i)
                                     ? smallForward
                                     : largeForward;
    const PhaseReport &reverse = motorIsActive(MotorSet::SMALL_5W, i)
                                     ? smallReverse
                                     : largeReverse;
    displayRpm[i] = (forward.rpm[i] + reverse.rpm[i]) / 2.0;
    displayCurrent[i] = (forward.current[i] + reverse.current[i]) / 2.0;
  }

  const double rpmDifference = differencePercent(sideRpm[0], sideRpm[1]);
  const double currentDifference = differencePercent(sideCurrent[0], sideCurrent[1]);
  const double currentDifferenceMa = std::fabs(sideCurrent[0] - sideCurrent[1]);
  const double coastDifference = differencePercent(measuredCoastTimes[0], measuredCoastTimes[1]);
  const double coastDifferenceMs =
      std::fabs(double(measuredCoastTimes[0]) - measuredCoastTimes[1]);
  const bool coastImbalanced = coastMeasured &&
                               coastDifference > sideCoastDifferenceLimitPct &&
                               coastDifferenceMs > 100;
  const int coastShortSide = measuredCoastTimes[0] < measuredCoastTimes[1] ? 0 : 1;
  const int largeRpmSide = repeatedSlowSide(largeForward, largeReverse);
  const int smallRpmSide = repeatedSlowSide(smallForward, smallReverse);
  const int largeCurrentSide = repeatedHighCurrentSide(largeForward, largeReverse);
  const int smallCurrentSide = repeatedHighCurrentSide(smallForward, smallReverse);

  int sideEvidence[2] = {0, 0};
  for (int evidence : {largeRpmSide, smallRpmSide, largeCurrentSide,
                       smallCurrentSide, coastImbalanced ? coastShortSide : -1}) {
    if (evidence >= 0)
      ++sideEvidence[evidence];
  }
  const int resistanceSide = sideEvidence[0] >= 2 || sideEvidence[1] >= 2
                                 ? (sideEvidence[0] > sideEvidence[1] ? 0 : 1)
                                 : -1;

  bool motorConcern[6] = {false, false, false, false, false, false};
  bool pairConcern[3] = {false, false, false};
  const auto repeatedSlowMotor = [&](const PhaseReport &forward,
                                     const PhaseReport &reverse,
                                     int leftIndex, int rightIndex) {
    if (!forward.valid || !reverse.valid)
      return -1;
    if (differencePercent(forward.rpm[leftIndex], forward.rpm[rightIndex]) <=
            motorRpmDifferenceLimitPct ||
        differencePercent(reverse.rpm[leftIndex], reverse.rpm[rightIndex]) <=
            motorRpmDifferenceLimitPct)
      return -1;
    const int forwardSlow = forward.rpm[leftIndex] < forward.rpm[rightIndex]
                                ? leftIndex
                                : rightIndex;
    const int reverseSlow = reverse.rpm[leftIndex] < reverse.rpm[rightIndex]
                                ? leftIndex
                                : rightIndex;
    return forwardSlow == reverseSlow ? forwardSlow : -1;
  };

  for (int pair = 0; pair < 3; ++pair) {
    const PhaseReport &forward = pair == 2 ? smallForward : largeForward;
    const PhaseReport &reverse = pair == 2 ? smallReverse : largeReverse;
    pairConcern[pair] = repeatedSlowMotor(forward, reverse, pair, pair + 3) >= 0;
  }

  // Only identify a specific 11W motor when it contributes substantially less
  // than its same-side 11W partner in both directions.
  for (int side = 0; side < 2; ++side) {
    const int first = side * 3;
    const int second = first + 1;
    const auto lowerCurrentMotor = [&](const PhaseReport &phase) {
      const double differenceMa = std::fabs(phase.current[first] - phase.current[second]);
      if (differenceMa <= motorCurrentDifferenceLimitMa ||
          differencePercent(phase.current[first], phase.current[second]) <=
              motorCurrentDifferenceLimitPct)
        return -1;
      return phase.current[first] < phase.current[second] ? first : second;
    };
    const int forwardLow = lowerCurrentMotor(largeForward);
    const int reverseLow = lowerCurrentMotor(largeReverse);
    if (forwardLow >= 0 && forwardLow == reverseLow)
      motorConcern[forwardLow] = true;
  }

  int firstMotorConcern = -1;
  int firstPairConcern = -1;
  for (int i = 0; i < 6; ++i) {
    if (motorConcern[i] && firstMotorConcern < 0)
      firstMotorConcern = i;
  }
  for (int pair = 0; pair < 3; ++pair) {
    if (pairConcern[pair] && firstPairConcern < 0)
      firstPairConcern = pair;
  }

  const bool testFailed = std::strcmp(result, "COMPLETE") != 0;
  const bool hasConcern =
      testFailed || resistanceSide >= 0 || firstMotorConcern >= 0 || firstPairConcern >= 0;
  const char *screenState = testFailed ? "FAIL" : hasConcern ? "CHECK" : "PASS";
  const std::uint32_t screenStateColor =
      testFailed ? 0x00FF4040 : hasConcern ? 0x00FFFF00 : 0x0000FF00;

  drawScreenFrame("DRIVEBASE HEALTH", "FWD+REV AVG", screenState, screenStateColor);

  const char *leftRpmState = largeRpmSide == 0 ? "LOW" : "OK";
  const char *rightRpmState = largeRpmSide == 1 ? "LOW" : "OK";
  const char *leftCurrentState = largeCurrentSide == 0 ? "HIGH" : "OK";
  const char *rightCurrentState = largeCurrentSide == 1 ? "HIGH" : "OK";
  const char *leftCoastState = coastImbalanced && coastShortSide == 0 ? "LOW" : "OK";
  const char *rightCoastState = coastImbalanced && coastShortSide == 1 ? "LOW" : "OK";

  pros::screen::set_pen(0x00FFFFFF);
  pros::screen::print(pros::E_TEXT_SMALL, 4, 25, "LEFT SIDE (11W)");
  pros::screen::print(pros::E_TEXT_SMALL, 246, 25, "RIGHT SIDE (11W)");
  pros::screen::print(pros::E_TEXT_SMALL, 4, 41, "RPM     %4.0f %-4s", sideRpm[0], leftRpmState);
  pros::screen::print(pros::E_TEXT_SMALL, 246, 41, "RPM     %4.0f %-4s", sideRpm[1], rightRpmState);
  pros::screen::print(pros::E_TEXT_SMALL, 4, 57, "Current %4.2fA %-4s", sideCurrent[0] / 1000.0,
                      leftCurrentState);
  pros::screen::print(pros::E_TEXT_SMALL, 246, 57, "Current %4.2fA %-4s", sideCurrent[1] / 1000.0,
                      rightCurrentState);
  pros::screen::print(pros::E_TEXT_SMALL, 4, 73, "Coast   %4ums %-4s", measuredCoastTimes[0], leftCoastState);
  pros::screen::print(pros::E_TEXT_SMALL, 246, 73, "Coast   %4ums %-4s", measuredCoastTimes[1], rightCoastState);

  pros::screen::print(pros::E_TEXT_SMALL, 4, 92, "MOTOR PAIRS       AVG RPM          AVG CURRENT");
  for (int pair = 0; pair < 3; ++pair) {
    const int leftIndex = pair;
    const int rightIndex = pair + 3;
    const char *pairState = pairConcern[pair] ? "DIFF" : "OK";
    if (motorConcern[leftIndex])
      pairState = motorName(leftIndex);
    else if (motorConcern[rightIndex])
      pairState = motorName(rightIndex);
    pros::screen::print(pros::E_TEXT_SMALL, 4, 108 + pair * 15,
                        "L%d/R%d          %3.0f/%-3.0f         %.2f/%.2fA",
                        pair + 1, pair + 1, displayRpm[leftIndex], displayRpm[rightIndex],
                        displayCurrent[leftIndex] / 1000.0,
                        displayCurrent[rightIndex] / 1000.0);
    pros::screen::set_pen(std::strcmp(pairState, "OK") == 0 ? 0x0000FF00 : 0x00FFFF00);
    pros::screen::print(pros::E_TEXT_SMALL, 430, 108 + pair * 15, "%s", pairState);
    pros::screen::set_pen(0x00FFFFFF);
  }

  char statusText[64];
  char nextText[64];
  if (testFailed) {
    if (failureMotor >= 0)
      std::snprintf(statusText, sizeof(statusText), "STATUS: %s %s",
                    motorName(failureMotor), result);
    else
      std::snprintf(statusText, sizeof(statusText), "STATUS: TEST %s", result);
    std::snprintf(nextText, sizeof(nextText), "B: CLEAR - FIX CONDITION AND RE-RUN A");
  } else if (resistanceSide >= 0) {
    std::snprintf(statusText, sizeof(statusText), "STATUS: %s SIDE RESISTANCE",
                  resistanceSide == 0 ? "LEFT" : "RIGHT");
    std::snprintf(nextText, sizeof(nextText), "NEXT: CHECK WHEELS/GEARS; PRESS Y");
  } else if (firstMotorConcern >= 0) {
    std::snprintf(statusText, sizeof(statusText), "STATUS: %s LOW CONTRIBUTION",
                  motorName(firstMotorConcern));
    std::snprintf(nextText, sizeof(nextText), "NEXT: PRESS Y TO ISOLATE MOTOR");
  } else if (firstPairConcern >= 0) {
    std::snprintf(statusText, sizeof(statusText), "STATUS: L%d/R%d SPEED DIFFERENCE",
                  firstPairConcern + 1, firstPairConcern + 1);
    std::snprintf(nextText, sizeof(nextText), "NEXT: PRESS Y TO ISOLATE MOTOR");
  } else {
    std::snprintf(statusText, sizeof(statusText), "STATUS: MOTOR GROUPS PASSED");
    std::snprintf(nextText, sizeof(nextText), coastImbalanced
                                                   ? "COAST DIFFERENCE SHOWN - B: CLEAR"
                                                   : "5.5W + 11W TESTS COMPLETE - B: CLEAR");
  }

  pros::screen::set_pen(screenStateColor);
  pros::screen::print(pros::E_TEXT_SMALL, 4, 162, "%s", statusText);
  pros::screen::set_pen(0x00FFFFFF);
  pros::screen::print(pros::E_TEXT_SMALL, 4, 179, "%s", nextText);
  pros::screen::print(pros::E_TEXT_SMALL, 410, 196, "B:CLEAR");
  logMessage(INFO,
             "DRIVE_DIAG,11W_left_rpm=%.1f,11W_right_rpm=%.1f,rpm_diff_pct=%.1f,"
             "11W_left_current_mA=%.0f,11W_right_current_mA=%.0f,current_diff_mA=%.0f,"
             "current_diff_pct=%.1f,left_coast_ms=%u,right_coast_ms=%u,coast_diff_pct=%.1f,"
             "evidence_left=%d,evidence_right=%d,status=%s\n",
             sideRpm[0], sideRpm[1], rpmDifference, sideCurrent[0], sideCurrent[1],
             currentDifferenceMa, currentDifference, measuredCoastTimes[0],
             measuredCoastTimes[1], coastDifference, sideEvidence[0], sideEvidence[1],
             statusText);
}


} // namespace barc::calibration_drive_test

#endif
