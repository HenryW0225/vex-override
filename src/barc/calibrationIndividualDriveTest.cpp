#include "barc/calibrationIndividualDriveTest.hpp"

#if CALIBRATION_BUILD

#include "barc/log.hpp"
#include "pros/rtos.hpp"
#include "pros/screen.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace barc::calibration_individual_drive_test {
namespace {

constexpr std::uint32_t averageStartMs = 1000;
constexpr std::uint32_t sampleIntervalMs = 20;
constexpr std::uint32_t telemetryIntervalMs = 1000;
constexpr std::uint32_t screenIntervalMs = 250;
constexpr int phaseCount = 6;
constexpr double maximumTemperature = 55;
constexpr double peerRpmDifferenceLimitPct = 10;
constexpr double peerCurrentDifferenceLimitPct = 30;
constexpr double peerCurrentDifferenceLimitMa = 150;
constexpr double directionDifferenceLimitPct = 20;
constexpr int faultConfirmSamples = 10;
constexpr int dropoutCurrentMa = 50;

constexpr std::array<std::uint32_t, 4> faultBits{
    pros::E_MOTOR_FAULT_MOTOR_OVER_TEMP,
    pros::E_MOTOR_FAULT_DRIVER_FAULT,
    pros::E_MOTOR_FAULT_OVER_CURRENT,
    pros::E_MOTOR_FAULT_DRV_OVER_CURRENT,
};

enum class MotorStatus {
  OK,
  CONFIG,
  NO_SIGNAL,
  STALLED,
  LOW_RPM,
  HIGH_LOAD,
  HIGH_CURRENT,
  DIRECTION,
  INTERMITTENT,
  HOT,
  INCOMPLETE,
};

struct Reading {
  int port = 0;
  bool installed = false;
  double signedRpm = 0;
  double rpm = 0;
  int current = 0;
  int voltage = 0;
  double power = 0;
  double torque = 0;
  double efficiency = 0;
  double temperature = 0;
  std::uint32_t faults = 0;
};

struct DirectionResult {
  bool valid = false;
  int samples = 0;
  double rpm = 0;
  double current = 0;
  double voltage = 0;
  double power = 0;
  double torque = 0;
  double efficiency = 0;
  int timeTo80Ms = -1;
  int dropoutSamples = 0;
  int disconnectedSamples = 0;
  double maximumTemperature = 0;
  std::uint32_t persistentFaults = 0;
  std::uint32_t observedFaults = 0;
};

struct MotorResult {
  int port = 0;
  int detectedRpm = 0;
  int peakCurrent = 0;
  double startTemperature = 0;
  double maximumTemperature = 0;
  DirectionResult direction[2];
  MotorStatus status = MotorStatus::INCOMPLETE;
};

const char *motorName(int index) {
  static const char *names[] = {"L1", "L2", "L3", "R1", "R2", "R3"};
  return names[index];
}

bool isSmallMotor(int index) {
  return index == 2 || index == 5;
}

int expectedRpm(int index) {
  return isSmallMotor(index) ? 200 : 600;
}

int peerIndex(int index) {
  static constexpr int peers[] = {1, 0, 5, 4, 3, 2};
  return peers[index];
}

double differencePercent(double first, double second) {
  const double average = (std::fabs(first) + std::fabs(second)) / 2.0;
  return average > 0.001 ? std::fabs(first - second) / average * 100.0 : 0.0;
}

const char *statusName(MotorStatus status) {
  switch (status) {
  case MotorStatus::OK:
    return "OK";
  case MotorStatus::CONFIG:
    return "CONFIG";
  case MotorStatus::NO_SIGNAL:
    return "NO SIGNAL";
  case MotorStatus::STALLED:
    return "STALLED";
  case MotorStatus::LOW_RPM:
    return "LOW RPM";
  case MotorStatus::HIGH_LOAD:
    return "HIGH LOAD";
  case MotorStatus::HIGH_CURRENT:
    return "HIGH AMPS";
  case MotorStatus::DIRECTION:
    return "DIRECTION";
  case MotorStatus::INTERMITTENT:
    return "INTERMITTENT";
  case MotorStatus::HOT:
    return "HOT";
  case MotorStatus::INCOMPLETE:
    return "INCOMPLETE";
  }
  return "CHECK";
}

const char *shortStatusName(MotorStatus status) {
  switch (status) {
  case MotorStatus::OK:
    return "OK";
  case MotorStatus::CONFIG:
    return "CFG";
  case MotorStatus::NO_SIGNAL:
    return "SIGNAL";
  case MotorStatus::STALLED:
    return "STALL";
  case MotorStatus::LOW_RPM:
    return "LOW";
  case MotorStatus::HIGH_LOAD:
    return "LOAD";
  case MotorStatus::HIGH_CURRENT:
    return "AMPS";
  case MotorStatus::DIRECTION:
    return "DIR";
  case MotorStatus::INTERMITTENT:
    return "INTMT";
  case MotorStatus::HOT:
    return "HOT";
  case MotorStatus::INCOMPLETE:
    return "N/A";
  }
  return "CHECK";
}

const char *faultName(std::uint32_t faults) {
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

int gearsetRpm(pros::MotorGears gearset) {
  if (gearset == pros::MotorGears::red)
    return 100;
  if (gearset == pros::MotorGears::green)
    return 200;
  if (gearset == pros::MotorGears::blue)
    return 600;
  return 0;
}

std::uint32_t statusColor(MotorStatus status) {
  if (status == MotorStatus::OK)
    return 0x0000FF00;
  if (status == MotorStatus::HOT || status == MotorStatus::STALLED ||
      status == MotorStatus::NO_SIGNAL)
    return 0x00FF4040;
  return 0x00FFFF00;
}

void drawFrame(const char *state, std::uint32_t color) {
  pros::screen::erase();
  pros::screen::set_pen(0x00FFFFFF);
  pros::screen::print(pros::E_TEXT_SMALL, 4, 3, "INDIVIDUAL MOTOR TEST");
  pros::screen::set_pen(color);
  pros::screen::print(pros::E_TEXT_SMALL, 420, 3, "%s", state);
  pros::screen::set_pen(0x00FFFFFF);
  pros::screen::draw_line(3, 20, 476, 20);
}

void drawRunningScreen(int phase, int leftIndex, int rightIndex, int directionIndex,
                       std::uint32_t elapsed, const Reading &left,
                       const Reading &right) {
  drawFrame("RUN", 0x0000FF00);
  pros::screen::print(pros::E_TEXT_SMALL, 190, 3, "%d/%d  12V %s", phase, phaseCount,
                      directionIndex == 0 ? "FWD" : "REV");
  pros::screen::draw_line(239, 22, 239, 122);

  pros::screen::print(pros::E_TEXT_SMALL, 4, 27, "%s  PORT %d  %s", motorName(leftIndex),
                      left.port,
                      isSmallMotor(leftIndex) ? "5.5W" : "11W");
  pros::screen::print(pros::E_TEXT_SMALL, 246, 27, "%s  PORT %d  %s",
                      motorName(rightIndex), right.port,
                      isSmallMotor(rightIndex) ? "5.5W" : "11W");
  pros::screen::print(pros::E_TEXT_SMALL, 4, 47, "RPM        %4.0f", left.rpm);
  pros::screen::print(pros::E_TEXT_SMALL, 246, 47, "RPM        %4.0f", right.rpm);
  pros::screen::print(pros::E_TEXT_SMALL, 4, 65, "Current   %4.2fA", left.current / 1000.0);
  pros::screen::print(pros::E_TEXT_SMALL, 246, 65, "Current   %4.2fA", right.current / 1000.0);
  pros::screen::print(pros::E_TEXT_SMALL, 4, 83, "Efficiency %3.0f%%", left.efficiency);
  pros::screen::print(pros::E_TEXT_SMALL, 246, 83, "Efficiency %3.0f%%", right.efficiency);
  pros::screen::print(pros::E_TEXT_SMALL, 4, 101, "Temperature %2.0fC", left.temperature);
  pros::screen::print(pros::E_TEXT_SMALL, 246, 101, "Temperature %2.0fC", right.temperature);

  pros::screen::draw_line(3, 124, 476, 124);
  pros::screen::print(pros::E_TEXT_SMALL, 4, 132, "ACTIVE: %s / %s", motorName(leftIndex),
                      motorName(rightIndex));
  pros::screen::print(pros::E_TEXT_SMALL, 4, 150, "TIME: %.1f / %.1f SEC", elapsed / 1000.0,
                      phaseTimeMs / 1000.0);
  pros::screen::print(pros::E_TEXT_SMALL, 300, 150, "X: ABORT");
  pros::screen::print(pros::E_TEXT_SMALL, 4, 168, "COMPLETED: %d / %d PHASES", phase - 1,
                      phaseCount);
  pros::screen::draw_rect(4, 191, 475, 205);
  const int progress = std::min(
      467, int((phase - 1 + elapsed / double(phaseTimeMs)) / phaseCount * 467));
  if (progress > 0) {
    pros::screen::set_pen(0x0000AAFF);
    pros::screen::fill_rect(6, 193, 6 + progress, 203);
    pros::screen::set_pen(0x00FFFFFF);
  }
}

} // namespace

void run(pros::Controller &controller, pros::MotorGroup &leftDrive,
         pros::MotorGroup &rightDrive) {
  std::array<pros::Motor, 6> motors{
      pros::Motor(leftDrive.get_port(0)), pros::Motor(leftDrive.get_port(1)),
      pros::Motor(leftDrive.get_port(2)), pros::Motor(rightDrive.get_port(0)),
      pros::Motor(rightDrive.get_port(1)), pros::Motor(rightDrive.get_port(2))};
  std::array<MotorResult, 6> results{};
  const char *directionNames[] = {"FORWARD", "REVERSE"};
  const std::uint32_t start = pros::millis();
  const char *testResult = "COMPLETE";
  bool stopped = false;
  int phase = 0;

  const auto readMotor = [&](int index) {
    pros::Motor &motor = motors[index];
    const int port = std::abs(int(motor.get_port()));
    if (!motor.is_installed())
      return Reading{port, false};
    const double signedRpm = motor.get_actual_velocity();
    return Reading{port,
                   true,
                   signedRpm,
                   std::fabs(signedRpm),
                   motor.get_current_draw(),
                   motor.get_voltage(),
                   std::fabs(motor.get_power()),
                   std::fabs(motor.get_torque()),
                   motor.get_efficiency(),
                   motor.get_temperature(),
                   motor.get_faults()};
  };
  const auto stopAll = [&]() {
    for (pros::Motor &motor : motors)
      motor.brake();
  };

  for (int i = 0; i < 6; ++i) {
    const Reading reading = readMotor(i);
    results[i].port = reading.port;
    results[i].detectedRpm = gearsetRpm(motors[i].get_gearing());
    results[i].startTemperature = reading.temperature;
    results[i].maximumTemperature = reading.temperature;
  }

  stopAll();
  logMessage(INFO,
             "DRIVE_INDIVIDUAL_START,time_ms=%u,pairs=3,phases=%d,command_mV=%d,"
             "phase_ms=%u,average_after_ms=%u,coast_ms=%u,battery_mV=%d\n",
             start, phaseCount, commandVoltageMv, phaseTimeMs, averageStartMs,
             coastTimeMs, pros::battery::get_voltage());
  logMessage(TELEMETRY,
             "DRIVE_INDIVIDUAL_HEADER,time_ms,phase,direction,motor,port,type,command_mV,"
             "installed,rpm,current_mA,voltage_mV,power_W,torque_Nm,efficiency_pct,"
             "temperature_C,faults\n");

  for (int pair = 0; pair < 3 && !stopped; ++pair) {
    const int indexes[] = {pair, pair + 3};
    for (int directionIndex = 0; directionIndex < 2 && !stopped; ++directionIndex) {
      ++phase;
      const int direction = directionIndex == 0 ? 1 : -1;
      const std::uint32_t phaseStart = pros::millis();
      std::array<Reading, 2> readings{};
      std::array<double, 2> rpmTotal{};
      std::array<double, 2> currentTotal{};
      std::array<double, 2> voltageTotal{};
      std::array<double, 2> powerTotal{};
      std::array<double, 2> torqueTotal{};
      std::array<double, 2> efficiencyTotal{};
      std::array<int, 2> samples{};
      std::array<int, 2> dropoutSamples{};
      std::array<std::uint32_t, 2> observedFaults{};
      std::array<std::uint32_t, 2> persistentFaults{};
      std::array<std::array<int, faultBits.size()>, 2> consecutiveFaultSamples{};
      std::uint32_t lastSample = 0;
      std::uint32_t lastTelemetry = 0;
      std::uint32_t lastScreen = 0;

      stopAll();
      for (int index : indexes)
        motors[index].move_voltage(direction * commandVoltageMv);

      logMessage(DEBUG,
                 "DRIVE_INDIVIDUAL_PHASE_START,phase=%d,left=%s,right=%s,direction=%s,"
                 "command_mV=%d,battery_mV=%d\n",
                 phase, motorName(indexes[0]), motorName(indexes[1]),
                 directionNames[directionIndex], direction * commandVoltageMv,
                 pros::battery::get_voltage());

      while (pros::millis() - phaseStart < phaseTimeMs) {
        const std::uint32_t now = pros::millis();
        const std::uint32_t elapsed = now - phaseStart;
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_X)) {
          testResult = "ABORTED";
          stopped = true;
          break;
        }

        if (now - lastSample >= sampleIntervalMs) {
          for (int side = 0; side < 2; ++side) {
            const int index = indexes[side];
            readings[side] = readMotor(index);
            const Reading &reading = readings[side];
            MotorResult &motorResult = results[index];
            DirectionResult &directionResult = motorResult.direction[directionIndex];

            motorResult.peakCurrent = std::max(motorResult.peakCurrent, reading.current);
            motorResult.maximumTemperature =
                std::max(motorResult.maximumTemperature, reading.temperature);
            observedFaults[side] |= reading.faults;

            if (directionResult.timeTo80Ms < 0 &&
                reading.signedRpm * direction >= expectedRpm(index) * 0.8)
              directionResult.timeTo80Ms = elapsed;

            if (elapsed >= averageStartMs) {
              ++samples[side];
              if (!reading.installed)
                ++directionResult.disconnectedSamples;
              rpmTotal[side] += reading.rpm;
              currentTotal[side] += reading.current;
              voltageTotal[side] += std::fabs(reading.voltage);
              powerTotal[side] += reading.power;
              torqueTotal[side] += reading.torque;
              efficiencyTotal[side] += reading.efficiency;
              if (reading.current < dropoutCurrentMa &&
                  reading.rpm < expectedRpm(index) * 0.2)
                ++dropoutSamples[side];

              for (std::size_t fault = 0; fault < faultBits.size(); ++fault) {
                if (reading.faults & faultBits[fault]) {
                  ++consecutiveFaultSamples[side][fault];
                  if (consecutiveFaultSamples[side][fault] >= faultConfirmSamples)
                    persistentFaults[side] |= faultBits[fault];
                } else {
                  consecutiveFaultSamples[side][fault] = 0;
                }
              }
            }
          }
          lastSample = now;
        }

        if (now - lastTelemetry >= telemetryIntervalMs) {
          for (int side = 0; side < 2; ++side) {
            const int index = indexes[side];
            const Reading &reading = readings[side];
            logMessage(TELEMETRY,
                       "DRIVE_INDIVIDUAL_DATA,%u,%d,%s,%s,%d,%s,%d,%d,%.1f,%d,%d,"
                       "%.2f,%.3f,%.1f,%.1f,%u\n",
                       now, phase, directionNames[directionIndex], motorName(index),
                       results[index].port, isSmallMotor(index) ? "5.5W" : "11W",
                       direction * commandVoltageMv, reading.installed, reading.rpm, reading.current,
                       reading.voltage, reading.power, reading.torque,
                       reading.efficiency, reading.temperature, reading.faults);
          }
          lastTelemetry = now;
        }

        if (now - lastScreen >= screenIntervalMs) {
          drawRunningScreen(phase, indexes[0], indexes[1], directionIndex, elapsed,
                            readings[0], readings[1]);
          lastScreen = now;
        }
        pros::delay(10);
      }

      stopAll();
      for (int side = 0; side < 2; ++side) {
        const int index = indexes[side];
        MotorResult &motorResult = results[index];
        DirectionResult &directionResult = motorResult.direction[directionIndex];
        const double divisor = samples[side] > 0 ? samples[side] : 1;
        directionResult.valid = samples[side] > 0;
        directionResult.samples = samples[side];
        directionResult.rpm = rpmTotal[side] / divisor;
        directionResult.current = currentTotal[side] / divisor;
        directionResult.voltage = voltageTotal[side] / divisor;
        directionResult.power = powerTotal[side] / divisor;
        directionResult.torque = torqueTotal[side] / divisor;
        directionResult.efficiency = efficiencyTotal[side] / divisor;
        directionResult.dropoutSamples = dropoutSamples[side];
        directionResult.maximumTemperature = motorResult.maximumTemperature;
        directionResult.persistentFaults = persistentFaults[side];
        directionResult.observedFaults = observedFaults[side];

        logMessage(
            TELEMETRY,
            "DRIVE_INDIVIDUAL_RESULT,phase=%d,motor=%s,port=%d,type=%s,direction=%s,"
            "command_mV=%d,samples=%d,avg_rpm=%.1f,time_to_80_ms=%d,avg_current_mA=%.0f,"
            "peak_current_mA=%d,avg_voltage_mV=%.0f,avg_power_W=%.2f,avg_torque_Nm=%.3f,"
            "avg_efficiency_pct=%.1f,max_temp_C=%.1f,dropout_samples=%d,disconnected_samples=%d,"
            "persistent_raw_faults=%u,observed_raw_faults=%u\n",
            phase, motorName(index), motorResult.port,
            isSmallMotor(index) ? "5.5W" : "11W", directionNames[directionIndex],
            direction * commandVoltageMv, directionResult.samples, directionResult.rpm,
            directionResult.timeTo80Ms, directionResult.current, motorResult.peakCurrent,
            directionResult.voltage, directionResult.power, directionResult.torque,
            directionResult.efficiency, directionResult.maximumTemperature,
            directionResult.dropoutSamples, directionResult.disconnectedSamples,
            directionResult.persistentFaults,
            directionResult.observedFaults);
      }

      logMessage(DEBUG,
                 "DRIVE_INDIVIDUAL_PHASE_STOP,phase=%d,left=%s,right=%s,direction=%s,reason=%s\n",
                 phase, motorName(indexes[0]), motorName(indexes[1]),
                 directionNames[directionIndex], stopped ? testResult : "COMPLETE");

      const std::uint32_t coastStart = pros::millis();
      while (!stopped && pros::millis() - coastStart < coastTimeMs) {
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_X)) {
          testResult = "ABORTED";
          stopped = true;
        }
        pros::delay(10);
      }
    }
  }

  stopAll();

  for (int index = 0; index < 6; ++index) {
    MotorResult &motor = results[index];
    const DirectionResult &forward = motor.direction[0];
    const DirectionResult &reverse = motor.direction[1];
    const int peer = peerIndex(index);
    const DirectionResult &peerForward = results[peer].direction[0];
    const DirectionResult &peerReverse = results[peer].direction[1];
    const bool complete = forward.valid && reverse.valid;
    const bool gearingCorrect = motor.detectedRpm == expectedRpm(index);
    const bool overTemperature =
        motor.maximumTemperature >= maximumTemperature ||
        ((forward.persistentFaults | reverse.persistentFaults) &
         pros::E_MOTOR_FAULT_MOTOR_OVER_TEMP);
    const bool overCurrent =
        ((forward.persistentFaults | reverse.persistentFaults) &
         (pros::E_MOTOR_FAULT_OVER_CURRENT | pros::E_MOTOR_FAULT_DRV_OVER_CURRENT));
    const bool noForwardResponse = forward.rpm < expectedRpm(index) * 0.2;
    const bool noReverseResponse = reverse.rpm < expectedRpm(index) * 0.2;
    const double averageCurrent = (forward.current + reverse.current) / 2.0;
    const bool disconnected =
        (forward.samples > 0 && forward.disconnectedSamples > forward.samples * 8 / 10) &&
        (reverse.samples > 0 && reverse.disconnectedSamples > reverse.samples * 8 / 10);
    const bool connectionDropout =
        forward.disconnectedSamples >= 5 || reverse.disconnectedSamples >= 5;
    const bool noSignal = disconnected ||
                          (noForwardResponse && noReverseResponse && averageCurrent < 100);
    const bool stalled = noForwardResponse && noReverseResponse && averageCurrent >= 100;
    const bool intermittent = connectionDropout ||
        (forward.samples > 0 && forward.dropoutSamples > forward.samples / 10) ||
        (reverse.samples > 0 && reverse.dropoutSamples > reverse.samples / 10);
    const bool directionMismatch =
        differencePercent(forward.rpm, reverse.rpm) > directionDifferenceLimitPct;
    const bool repeatedlySlow =
        complete && peerForward.valid && peerReverse.valid &&
        forward.rpm < peerForward.rpm * (1.0 - peerRpmDifferenceLimitPct / 100.0) &&
        reverse.rpm < peerReverse.rpm * (1.0 - peerRpmDifferenceLimitPct / 100.0);
    const auto materiallyHigherCurrent = [](double current, double peerCurrent) {
      return current - peerCurrent > peerCurrentDifferenceLimitMa &&
             differencePercent(current, peerCurrent) > peerCurrentDifferenceLimitPct;
    };
    const bool repeatedlyHighCurrent =
        complete && peerForward.valid && peerReverse.valid &&
        materiallyHigherCurrent(forward.current, peerForward.current) &&
        materiallyHigherCurrent(reverse.current, peerReverse.current);

    if (!complete)
      motor.status = MotorStatus::INCOMPLETE;
    else if (noSignal)
      motor.status = MotorStatus::NO_SIGNAL;
    else if (!gearingCorrect)
      motor.status = MotorStatus::CONFIG;
    else if (overTemperature)
      motor.status = MotorStatus::HOT;
    else if (stalled)
      motor.status = MotorStatus::STALLED;
    else if (intermittent)
      motor.status = MotorStatus::INTERMITTENT;
    else if (repeatedlySlow && repeatedlyHighCurrent)
      motor.status = MotorStatus::HIGH_LOAD;
    else if (repeatedlySlow)
      motor.status = MotorStatus::LOW_RPM;
    else if (overCurrent || repeatedlyHighCurrent)
      motor.status = MotorStatus::HIGH_CURRENT;
    else if (directionMismatch)
      motor.status = MotorStatus::DIRECTION;
    else
      motor.status = MotorStatus::OK;
  }

  int firstConcern = -1;
  for (int index = 0; index < 6; ++index) {
    if (results[index].status != MotorStatus::OK && firstConcern < 0)
      firstConcern = index;
  }

  const bool aborted = std::strcmp(testResult, "COMPLETE") != 0;
  const bool passed = !aborted && firstConcern < 0;
  drawFrame(aborted ? "ABORT" : passed ? "PASS" : "CHECK",
            aborted ? 0x00FF4040 : passed ? 0x0000FF00 : 0x00FFFF00);

  pros::screen::set_pen(0x00FFFFFF);
  pros::screen::print(pros::E_TEXT_SMALL, 4, 27,
                      "MTR  P TYPE   RPM F/R   CURRENT F/R  EFF TEMP STATUS");
  pros::screen::draw_line(3, 39, 476, 39);

  logMessage(INFO, "\nINDIVIDUAL DRIVE MOTOR STATUS - %s\n",
             aborted ? testResult : passed ? "PASS" : "CHECK");
  logMessage(INFO,
             "Motor Port Type Gear RPM F/R Current F/R Efficiency F/R PeakA MaxTemp Time80 F/R "
             "Status Limit PersistentRawFlag\n");

  for (int index = 0; index < 6; ++index) {
    const MotorResult &motor = results[index];
    const DirectionResult &forward = motor.direction[0];
    const DirectionResult &reverse = motor.direction[1];
    const double averageEfficiency = (forward.efficiency + reverse.efficiency) / 2.0;
    const std::uint32_t persistentFaults =
        forward.persistentFaults | reverse.persistentFaults;
    const std::uint32_t safetyLimit =
        persistentFaults & (pros::E_MOTOR_FAULT_MOTOR_OVER_TEMP |
                            pros::E_MOTOR_FAULT_OVER_CURRENT |
                            pros::E_MOTOR_FAULT_DRV_OVER_CURRENT);
    const int y = 44 + index * 17;

    pros::screen::set_pen(statusColor(motor.status));
    pros::screen::print(pros::E_TEXT_SMALL, 4, y, "%s", motorName(index));
    pros::screen::set_pen(0x00FFFFFF);
    pros::screen::print(pros::E_TEXT_SMALL, 35, y, "%2d", motor.port);
    pros::screen::print(pros::E_TEXT_SMALL, 65, y, "%s", isSmallMotor(index) ? "5W" : "11W");
    pros::screen::print(pros::E_TEXT_SMALL, 106, y, "%3.0f/%-3.0f", forward.rpm, reverse.rpm);
    pros::screen::print(pros::E_TEXT_SMALL, 190, y, "%.2f/%.2fA", forward.current / 1000.0,
                        reverse.current / 1000.0);
    pros::screen::print(pros::E_TEXT_SMALL, 296, y, "%3.0f%%", averageEfficiency);
    pros::screen::print(pros::E_TEXT_SMALL, 342, y, "%2.0fC", motor.maximumTemperature);
    pros::screen::set_pen(statusColor(motor.status));
    pros::screen::print(pros::E_TEXT_SMALL, 385, y, "%s", shortStatusName(motor.status));
    pros::screen::set_pen(0x00FFFFFF);

    logMessage(INFO,
               "%-5s %4d %-4s %4d %5.1f/%-5.1f %5.2f/%-5.2fA %6.1f/%-6.1f%% "
               "%5.2fA %6.1fC %5d/%-5d %-12s %-12s %s\n",
               motorName(index), motor.port, isSmallMotor(index) ? "5.5W" : "11W",
               motor.detectedRpm, forward.rpm, reverse.rpm, forward.current / 1000.0,
               reverse.current / 1000.0, forward.efficiency, reverse.efficiency,
               motor.peakCurrent / 1000.0, motor.maximumTemperature, forward.timeTo80Ms,
               reverse.timeTo80Ms, statusName(motor.status), faultName(safetyLimit),
               faultName(persistentFaults));
  }

  pros::screen::draw_line(3, 150, 476, 150);
  char statusText[80];
  char reasonText[80];
  char nextText[80];
  if (aborted) {
    std::snprintf(statusText, sizeof(statusText), "STATUS: TEST %s", testResult);
    std::snprintf(reasonText, sizeof(reasonText), "RESULTS ARE INCOMPLETE");
    std::snprintf(nextText, sizeof(nextText), "NEXT: CLEAR AND RUN Y AGAIN");
  } else if (firstConcern >= 0) {
    const MotorResult &motor = results[firstConcern];
    std::snprintf(statusText, sizeof(statusText), "STATUS: CHECK %s / PORT %d",
                  motorName(firstConcern), motor.port);
    std::snprintf(reasonText, sizeof(reasonText), "REASON: %s",
                  statusName(motor.status));
    if (motor.status == MotorStatus::NO_SIGNAL)
      std::snprintf(nextText, sizeof(nextText), "NEXT: CHECK CABLE/PORT; SWAP AND RERUN");
    else if (motor.status == MotorStatus::HIGH_LOAD ||
             motor.status == MotorStatus::STALLED)
      std::snprintf(nextText, sizeof(nextText), "NEXT: CHECK MOTOR/GEARS; SWAP AND RERUN");
    else
      std::snprintf(nextText, sizeof(nextText), "NEXT: CHECK PATH; SWAP MOTOR AND RERUN");
  } else {
    std::snprintf(statusText, sizeof(statusText), "STATUS: ALL 6 MOTOR PATHS PASSED");
    std::snprintf(reasonText, sizeof(reasonText), "RPM/CURRENT CONSISTENT FWD + REV");
    std::snprintf(nextText, sizeof(nextText), "NEXT: PRESS A FOR FULL DRIVEBASE TEST");
  }

  pros::screen::set_pen(aborted ? 0x00FF4040 : passed ? 0x0000FF00 : 0x00FFFF00);
  pros::screen::print(pros::E_TEXT_SMALL, 4, 158, "%s", statusText);
  pros::screen::set_pen(0x00FFFFFF);
  pros::screen::print(pros::E_TEXT_SMALL, 4, 177, "%s", reasonText);
  pros::screen::print(pros::E_TEXT_SMALL, 4, 196, "%s", nextText);
  pros::screen::print(pros::E_TEXT_SMALL, 410, 216, "B:CLEAR");

  logMessage(INFO,
             "INDIVIDUAL_DRIVE_DIAG,status=%s,first_concern=%s,port=%d,reason=%s\n",
             aborted ? testResult : passed ? "PASS" : "CHECK",
             firstConcern >= 0 ? motorName(firstConcern) : "NONE",
             firstConcern >= 0 ? results[firstConcern].port : 0,
             firstConcern >= 0 ? statusName(results[firstConcern].status) : "ALL_PATHS_PASSED");
  logMessage(INFO,
             "F/R values are fixed-12V averages after the first %u ms; raw faults are informational.\n",
             averageStartMs);
  logMessage(DEBUG,
             "DRIVE_INDIVIDUAL_STOP,time_ms=%u,reason=%s,elapsed_ms=%u,battery_mV=%d\n",
             pros::millis(), testResult, pros::millis() - start,
             pros::battery::get_voltage());
}

} // namespace barc::calibration_individual_drive_test

#endif
