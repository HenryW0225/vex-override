#include "barc/calibrationMode.hpp"

#if CALIBRATION_BUILD

#include "barc/chassis.hpp"
#include "barc/log.hpp"
#include "barc/scoringMech.hpp"
#include "pros/screen.hpp"
#include "pros/rtos.hpp"
#include <algorithm>
#include <array>
#include <cmath>

using namespace barc;

namespace {

constexpr int spoolMoveVoltage = 2000;
constexpr int spoolTensionVoltage = 1000;
constexpr std::uint32_t spoolTensionDelayMs = 500;
constexpr std::uint32_t spoolTensionGraceMs = 100;
constexpr std::uint32_t spoolTensionTimeoutMs = 1000;
constexpr double spoolTensionMaximumRpm = 10;
constexpr int spoolTensionMinimumCurrentMa = 250;
constexpr int spoolTensionConfirmCycles = 5;
constexpr std::uint32_t spoolTelemetryIntervalMs = 100;

constexpr int liftCycleUpRpm = 200;
constexpr int liftCycleDownVoltage = 4000;
constexpr int liftCycleBottomVoltage = 1800;
constexpr int liftCycleDownRampStep = 250;
constexpr double liftCycleTopContactMinimum = 3000;
constexpr double liftCycleHardTop = 3500;
constexpr double liftCycleBottomPosition = 5;
constexpr double liftCycleHardBottom = -30;
constexpr double liftCycleBottomSlowdown = 500;
constexpr double liftCycleStartWindow = 30;
constexpr double liftCycleMinimumProgress = 0.5;
constexpr int liftCycleContactCycles = 8;
constexpr int liftCycleJamCycles = 50;
constexpr std::uint32_t liftCycleClampWaitMs = 300;
constexpr std::uint32_t liftCycleTopSettleMs = 250;
constexpr std::uint32_t liftCycleTimeoutMs = 12000;
constexpr std::uint32_t liftCycleTelemetryIntervalMs = 50;

constexpr std::uint32_t drivePhaseTimeMs = 3000;
constexpr std::uint32_t driveAverageStartMs = 1000;
constexpr std::uint32_t driveCoastTimeMs = 1000;
constexpr std::uint32_t driveSampleIntervalMs = 100;
constexpr std::uint32_t driveTelemetryIntervalMs = 200;
constexpr double driveMaximumTemperature = 55;
constexpr int individualDrivePercent = 50;
constexpr std::uint32_t individualDriveTimeMs = 2000;
constexpr std::uint32_t individualDriveAverageStartMs = 500;
constexpr std::uint32_t individualDriveCoastMs = 300;
constexpr std::uint32_t screenIntervalMs = 250;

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

bool tensionMotor(pros::Motor &motor, int &resistanceCycles, bool checkResistance) {
  if (resistanceCycles >= spoolTensionConfirmCycles) {
    motor.brake();
    return true;
  }

  motor.move_voltage(spoolTensionVoltage);
  if (!checkResistance) {
    return false;
  }

  const bool resistance = std::fabs(motor.get_actual_velocity()) <= spoolTensionMaximumRpm &&
                          motor.get_current_draw() >= spoolTensionMinimumCurrentMa;
  resistanceCycles = resistance ? resistanceCycles + 1 : 0;

  if (resistanceCycles >= spoolTensionConfirmCycles) {
    motor.brake();
    return true;
  }
  return false;
}

} // namespace

CalibrationMode::CalibrationMode(pros::Controller &controller, Chassis &chassis, ScoringMech &scoringMech,
                                 pros::MotorGroup &leftDrive, pros::MotorGroup &rightDrive,
                                 pros::Motor &cascadeLeft, pros::Motor &cascadeRight)
    : controller(controller), chassis(chassis), scoringMech(scoringMech), leftDrive(leftDrive),
      rightDrive(rightDrive), cascadeLeft(cascadeLeft), cascadeRight(cascadeRight) {}

void CalibrationMode::run() {
  scoringMech.resetCascade();
  chassis.setMovementsEnabled(false);
  chassis.move(0);
  leftDrive.set_brake_mode(pros::MotorBrake::coast);
  rightDrive.set_brake_mode(pros::MotorBrake::coast);
  cascadeLeft.set_brake_mode(pros::MotorBrake::brake);
  cascadeRight.set_brake_mode(pros::MotorBrake::brake);

  controller.set_text(0, 0, "CALIBRATION SLOT 8");
  pros::screen::erase();
  showIdleScreen();

  logMessage(INFO,
             "CALIBRATION_CONTROLS,left=SPOOL_LEFT,right=SPOOL_RIGHT,left_plus_right=TENSION,"
             "up=LIFT_CYCLE_200RPM,down=ZERO_LIFT,x=ABORT,A=DRIVE_SYNC_TEST,Y=INDIVIDUAL_MOTOR_TEST,"
             "B=CLEAR_RESULT,"
             "spool_mV=%d,tension_delay_ms=%u,tension_mV=%d,tension_max_rpm=%.0f,tension_min_current_mA=%d,"
             "tension_confirm_ms=%d,tension_timeout_ms=%u,drive_phase_ms=%u,drive_coast_ms=%u\n",
             spoolMoveVoltage, spoolTensionDelayMs, spoolTensionVoltage, spoolTensionMaximumRpm,
             spoolTensionMinimumCurrentMa, spoolTensionConfirmCycles * 10, spoolTensionTimeoutMs,
             drivePhaseTimeMs, driveCoastTimeMs);
  logMessage(TELEMETRY,
             "DRIVE_TEST_HEADER,time_ms,phase,direction,target_pct,target_11W_rpm,target_5W_rpm,phase_ms,motor,port,rpm,"
             "normalized_speed_pct,wheel_rpm,current_mA,voltage_mV,electrical_input_W,power_W,"
             "torque_Nm,wheel_torque_Nm,efficiency_pct,temperature_C,faults\n");
  logMessage(TELEMETRY,
             "CALIBRATION_LIFT_HEADER,time_ms,cycle,elapsed_ms,phase,right_cmd,left_cmd,right_pos,left_pos,"
             "offset,right_rpm,left_rpm,right_current_mA,left_current_mA,right_torque_Nm,left_torque_Nm,"
             "right_temp_C,left_temp_C,battery_mV\n");

  std::uint32_t last = pros::millis();
  while (true) {
    const bool leftPressed = controller.get_digital(pros::E_CONTROLLER_DIGITAL_LEFT);
    const bool rightPressed = controller.get_digital(pros::E_CONTROLLER_DIGITAL_RIGHT);

    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_UP)) {
      resultsVisible = false;
      runLiftCycle();
    } else if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
      runDriveTest();
    } else if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_Y)) {
      runIndividualDriveTest();
    } else if (tensionChordActive) {
      if (!leftPressed && !rightPressed) {
        tensionChordActive = false;
      }
      stopSpools();
    } else if (leftPressed && rightPressed) {
      resultsVisible = false;
      tensionChordActive = true;
      startSpoolTension();
      stopSpools();
    } else if (leftPressed) {
      resultsVisible = false;
      moveSpools(-1);
    } else if (rightPressed) {
      resultsVisible = false;
      moveSpools(1);
    } else {
      stopSpools();
    }

    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_DOWN)) {
      resultsVisible = false;
      zeroCascade();
    }
    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) {
      resultsVisible = false;
      pros::screen::erase();
      showIdleScreen();
    }
    if (!resultsVisible && pros::millis() - lastScreenUpdate >= screenIntervalMs) {
      showIdleScreen();
      lastScreenUpdate = pros::millis();
    }

    pros::c::task_delay_until(&last, 10);
  }
}

void CalibrationMode::moveSpools(int direction) {
  if (spoolStage != SpoolStage::MOVING || spoolDirection != direction) {
    leftResistanceCycles = rightResistanceCycles = 0;

    logMessage(DEBUG,
               "CALIBRATION_EVENT,%u,event=SPOOL_START,direction=%s,mV=%d,right_pos=%.1f,left_pos=%.1f,offset=%.1f\n",
               pros::millis(), direction < 0 ? "LEFT" : "RIGHT", spoolMoveVoltage, cascadeRight.get_position(),
               cascadeLeft.get_position(), cascadeRight.get_position() - cascadeLeft.get_position());
  }

  spoolStage = SpoolStage::MOVING;
  spoolDirection = direction;
  spoolStageStart = pros::millis();
  // The left motor is reversed in config.cpp. Opposite logical commands make
  // both physical shafts rotate in the same direction.
  cascadeRight.move_voltage(direction * spoolMoveVoltage);
  cascadeLeft.move_voltage(-direction * spoolMoveVoltage);

  if (pros::millis() - lastSpoolLog >= spoolTelemetryIntervalMs) {
    lastSpoolLog = pros::millis();
    logMessage(TELEMETRY,
               "CALIBRATION_SPOOL,%u,direction=%s,right_pos=%.1f,left_pos=%.1f,offset=%.1f,right_rpm=%.1f,"
               "left_rpm=%.1f,right_current_mA=%d,left_current_mA=%d\n",
               pros::millis(), direction < 0 ? "LEFT" : "RIGHT", cascadeRight.get_position(),
               cascadeLeft.get_position(), cascadeRight.get_position() - cascadeLeft.get_position(),
               cascadeRight.get_actual_velocity(), cascadeLeft.get_actual_velocity(), cascadeRight.get_current_draw(),
               cascadeLeft.get_current_draw());
  }
}

void CalibrationMode::stopSpools() {
  const std::uint32_t now = pros::millis();

  if (spoolStage == SpoolStage::MOVING) {
    cascadeLeft.brake();
    cascadeRight.brake();
    spoolStage = SpoolStage::WAITING;
    spoolStageStart = now;
    logMessage(DEBUG, "CALIBRATION_EVENT,%u,event=SPOOL_RELEASE,right_pos=%.1f,left_pos=%.1f,offset=%.1f\n", now,
               cascadeRight.get_position(), cascadeLeft.get_position(),
               cascadeRight.get_position() - cascadeLeft.get_position());
    return;
  }

  if (spoolStage == SpoolStage::WAITING) {
    cascadeLeft.brake();
    cascadeRight.brake();
    if (now - spoolStageStart >= spoolTensionDelayMs) {
      startSpoolTension();
    }
    return;
  }

  if (spoolStage == SpoolStage::TENSIONING) {
    const std::uint32_t elapsed = now - spoolStageStart;
    const bool checkResistance = elapsed >= spoolTensionGraceMs;
    const bool leftDone = tensionMotor(cascadeLeft, leftResistanceCycles, checkResistance);
    const bool rightDone = tensionMotor(cascadeRight, rightResistanceCycles, checkResistance);

    if (now - lastSpoolLog >= spoolTelemetryIntervalMs) {
      lastSpoolLog = now;
      logMessage(TELEMETRY,
                 "CALIBRATION_TENSION,%u,elapsed_ms=%u,right_done=%d,left_done=%d,right_pos=%.1f,left_pos=%.1f,"
                 "right_rpm=%.1f,left_rpm=%.1f,right_current_mA=%d,left_current_mA=%d\n",
                 now, elapsed, rightDone, leftDone, cascadeRight.get_position(), cascadeLeft.get_position(),
                 cascadeRight.get_actual_velocity(), cascadeLeft.get_actual_velocity(),
                 cascadeRight.get_current_draw(), cascadeLeft.get_current_draw());
    }

    const bool timedOut = elapsed >= spoolTensionTimeoutMs;
    if ((leftDone && rightDone) || timedOut) {
      cascadeLeft.brake();
      cascadeRight.brake();
      lastTensionSuccessful = leftDone && rightDone;
      spoolStage = SpoolStage::IDLE;
      spoolDirection = 0;
      logMessage(DEBUG,
                 "CALIBRATION_EVENT,%u,event=SPOOL_TENSION_DONE,reason=%s,right_done=%d,left_done=%d,"
                 "right_pos=%.1f,left_pos=%.1f,offset=%.1f\n",
                 now, leftDone && rightDone ? "CONTACT" : "TIMEOUT", rightDone, leftDone,
                 cascadeRight.get_position(), cascadeLeft.get_position(),
                 cascadeRight.get_position() - cascadeLeft.get_position());
    }
    return;
  }

  cascadeLeft.brake();
  cascadeRight.brake();
}

void CalibrationMode::startSpoolTension() {
  cascadeLeft.brake();
  cascadeRight.brake();
  spoolStage = SpoolStage::TENSIONING;
  spoolDirection = 0;
  spoolStageStart = pros::millis();
  lastTensionSuccessful = false;
  leftResistanceCycles = rightResistanceCycles = 0;
  logMessage(DEBUG, "CALIBRATION_EVENT,%u,event=SPOOL_TENSION_START,mV=%d\n", spoolStageStart,
             spoolTensionVoltage);
}

void CalibrationMode::cancelSpoolMovement() {
  cascadeLeft.brake();
  cascadeRight.brake();
  spoolStage = SpoolStage::IDLE;
  spoolDirection = 0;
  spoolStageStart = 0;
  tensionChordActive = false;
  leftResistanceCycles = rightResistanceCycles = 0;
}

void CalibrationMode::zeroCascade() {
  cancelSpoolMovement();
  scoringMech.zeroCascade();
}

void CalibrationMode::runLiftCycle() {
  cancelSpoolMovement();
  resultsVisible = false;

  const std::array<double, 2> initial = {cascadeRight.get_position(), cascadeLeft.get_position()};
  if (std::fabs(initial[0]) > liftCycleStartWindow || std::fabs(initial[1]) > liftCycleStartWindow) {
    logMessage(DEBUG,
               "CALIBRATION_LIFT_REJECT,time_ms=%u,reason=NOT_AT_BOTTOM,right_pos=%.1f,left_pos=%.1f,"
               "start_window=%.1f\n",
               pros::millis(), initial[0], initial[1], liftCycleStartWindow);
    pros::screen::erase();
    pros::screen::print(pros::E_TEXT_SMALL, 0, "LIFT TEST NOT STARTED                        ");
    pros::screen::print(pros::E_TEXT_SMALL, 1, "Lift must be at the bottom first             ");
    pros::screen::print(pros::E_TEXT_SMALL, 2, "Right:%7.1f  Left:%7.1f                  ", initial[0], initial[1]);
    pros::screen::print(pros::E_TEXT_SMALL, 3, "Press DOWN to zero at the physical bottom    ");
    resultsVisible = true;
    return;
  }

  pros::Motor *motors[] = {&cascadeRight, &cascadeLeft};
  const char *motorNames[] = {"RIGHT", "LEFT"};
  int minimumBattery = pros::battery::get_voltage();
  double maximumOffset = 0;

  const int cycle = ++liftCycleNumber;
  const std::uint32_t cycleStart = pros::millis();
  const auto aborted = [this]() { return controller.get_digital(pros::E_CONTROLLER_DIGITAL_X); };

  struct Reading {
    double rpm;
    int current;
    double torque;
    double temperature;
  };

  auto sample = [&](const char *phase, const std::array<int, 2> &commands, double startingOffset) {
    std::array<Reading, 2> reading{};
    for (int i = 0; i < 2; ++i) {
      Reading &r = reading[i];
      r.rpm = motors[i]->get_actual_velocity();
      r.current = motors[i]->get_current_draw();
      r.torque = motors[i]->get_torque();
      r.temperature = motors[i]->get_temperature();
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
               pros::millis(), cycle, pros::millis() - cycleStart, phase, commands[0], commands[1], rightPosition,
               leftPosition, offset, reading[0].rpm, reading[1].rpm, reading[0].current, reading[1].current,
               reading[0].torque, reading[1].torque, reading[0].temperature, reading[1].temperature,
               pros::battery::get_voltage());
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
             cycleStart, cycle, liftCycleUpRpm, liftCycleDownVoltage, liftCycleBottomVoltage,
             liftCycleTopContactMinimum, liftCycleHardTop);

  scoringMech.setRaise(true);
  while (pros::millis() - cycleStart < liftCycleClampWaitMs) {
    if (aborted()) {
      result = "DRIVER_ABORT";
      failed = true;
      break;
    }
    pros::delay(10);
  }

  if (!failed) {
    scoringMech.zeroCascade();
    for (pros::Motor *motor : motors) {
      motor->set_brake_mode(pros::MotorBrake::hold);
    }

    const std::uint32_t upStart = pros::millis();
    std::uint32_t lastTelemetry = 0;
    std::array<double, 2> previous = {0, 0};
    std::array<int, 2> blocked = {0, 0};
    std::array<bool, 2> done = {false, false};
    std::array<int, 2> commands = {liftCycleUpRpm, liftCycleUpRpm};

    while (!failed && (!done[0] || !done[1])) {
      const std::uint32_t now = pros::millis();
      std::array<double, 2> position = {motors[0]->get_position(), motors[1]->get_position()};
      if (aborted()) {
        result = "DRIVER_ABORT";
        failed = true;
      } else if (now - cycleStart >= liftCycleTimeoutMs) {
        result = "CYCLE_TIMEOUT";
        failed = true;
      } else if (position[0] >= liftCycleHardTop || position[1] >= liftCycleHardTop) {
        result = "HARD_TOP_LIMIT";
        failed = true;
      }

      for (int i = 0; i < 2; ++i) {
        if (!done[i]) {
          blocked[i] = std::fabs(position[i] - previous[i]) <= liftCycleMinimumProgress ? blocked[i] + 1 : 0;
          if (position[i] >= liftCycleTopContactMinimum && blocked[i] >= liftCycleContactCycles) {
            done[i] = true;
            logMessage(DEBUG,
                       "CALIBRATION_LIFT_CONTACT,time_ms=%u,cycle=%d,motor=%s,pos=%.1f,rpm=%.1f,"
                       "current_mA=%d,torque_Nm=%.3f\n",
                       now, cycle, motorNames[i], position[i], motors[i]->get_actual_velocity(),
                       motors[i]->get_current_draw(), motors[i]->get_torque());
          } else if (position[i] < liftCycleTopContactMinimum && blocked[i] >= liftCycleJamCycles) {
            result = i == 0 ? "RIGHT_MID_TRAVEL_JAM" : "LEFT_MID_TRAVEL_JAM";
            failed = true;
          }
        }
        commands[i] = failed || done[i] ? 0 : liftCycleUpRpm;
        if (commands[i] == 0) {
          motors[i]->brake();
        } else {
          motors[i]->move_velocity(commands[i]);
        }
        previous[i] = position[i];
      }

      if (now - lastTelemetry >= liftCycleTelemetryIntervalMs) {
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
    while (pros::millis() - settleStart < liftCycleTopSettleMs) {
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
      std::array<double, 2> position = {motors[0]->get_position(), motors[1]->get_position()};
      if (aborted()) {
        result = "DRIVER_ABORT";
        failed = true;
      } else if (now - cycleStart >= liftCycleTimeoutMs) {
        result = "CYCLE_TIMEOUT";
        failed = true;
      } else if (position[0] <= liftCycleHardBottom || position[1] <= liftCycleHardBottom) {
        result = "HARD_BOTTOM_LIMIT";
        failed = true;
      }

      downCommand = std::min(liftCycleDownVoltage, downCommand + liftCycleDownRampStep);
      for (int i = 0; i < 2; ++i) {
        if (!done[i]) {
          blocked[i] = previous[i] - position[i] <= liftCycleMinimumProgress ? blocked[i] + 1 : 0;
          if (position[i] <= liftCycleBottomPosition) {
            done[i] = true;
          } else if (blocked[i] >= liftCycleJamCycles) {
            result = i == 0 ? "RIGHT_DOWN_JAM" : "LEFT_DOWN_JAM";
            failed = true;
          }
        }

        const double ratio = std::clamp(position[i] / liftCycleBottomSlowdown, 0.0, 1.0);
        const int limit = liftCycleBottomVoltage + int(ratio * (liftCycleDownVoltage - liftCycleBottomVoltage));
        commands[i] = failed || done[i] ? 0 : -std::min(downCommand, limit);
        if (commands[i] == 0) {
          motors[i]->brake();
        } else {
          motors[i]->move_voltage(commands[i]);
        }
        previous[i] = position[i];
      }

      if (now - lastTelemetry >= liftCycleTelemetryIntervalMs) {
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
    startSpoolTension();
    while (spoolStage != SpoolStage::IDLE) {
      if (aborted()) {
        result = "DRIVER_ABORT";
        failed = true;
        cancelSpoolMovement();
        break;
      }
      stopSpools();
      pros::delay(10);
    }
    if (!failed && !lastTensionSuccessful) {
      result = "TENSION_TIMEOUT";
      failed = true;
    }
  }

  if (failed) {
    cancelSpoolMovement();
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
             cycle, result, pros::millis() - cycleStart, upTime, downTime, top[0], top[1], top[0] - top[1],
             bottom[0], bottom[1], bottom[0] - bottom[1], finalRight, finalLeft, finalRight - finalLeft,
             maximumOffset, minimumBattery);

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
  resultsVisible = true;
}

void CalibrationMode::runDriveTest() {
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
    bool overCurrent = false;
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
    std::uint32_t faults = 0;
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

  // The external gearing makes 600 RPM from an 11W motor equivalent to
  // 200 RPM from a 5.5W motor at the wheels.
  const int targetPercents[] = {25, 50, 75, 100};
  const char *directionNames[2] = {"FORWARD", "REVERSE"};
  constexpr int phaseCount = 8;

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
                   motors.get_faults(motorIndex),
                   motors.is_over_current(motorIndex) == 1};
  };
  const auto stopDrive = [&]() {
    for (pros::Motor &motor : driveMotors) {
      motor.brake();
    }
  };
  const auto commandDrive = [&](int direction, int targetPercent) {
    const int target11W = direction * 600 * targetPercent / 100;
    const int target5W = direction * 200 * targetPercent / 100;
    for (int i = 0; i < 6; ++i) {
      const bool smallMotor = i == 2 || i == 5;
      driveMotors[i].move_velocity(smallMotor ? target5W : target11W);
    }
  };

  cancelSpoolMovement();
  resultsVisible = false;
  const std::uint32_t start = pros::millis();
  const char *result = "COMPLETE";
  bool stopped = false;
  int phaseNumber = 0;
  std::array<MotorReport, 6> motorReports{};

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
             "DRIVE_TEST_START,time_ms=%u,phases=%d,phase_ms=%u,average_after_ms=%u,coast_ms=%u,"
             "battery_mV=%d\n",
             start, phaseCount, drivePhaseTimeMs, driveAverageStartMs, driveCoastTimeMs,
             pros::battery::get_voltage());

  for (int targetPercent : targetPercents) {
    for (int directionIndex = 0; directionIndex < 2 && !stopped; ++directionIndex) {
        ++phaseNumber;
        const int direction = directionIndex == 0 ? 1 : -1;
        const int target11W = 600 * targetPercent / 100;
        const int target5W = 200 * targetPercent / 100;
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
                   "DRIVE_PHASE_START,phase=%d,direction=%s,target_pct=%d,target_11W_rpm=%d,"
                   "target_5W_rpm=%d,battery_mV=%d\n",
                   phaseNumber, directionNames[directionIndex], targetPercent, target11W, target5W,
                   pros::battery::get_voltage());
        commandDrive(direction, targetPercent);

        while (pros::millis() - phaseStart < drivePhaseTimeMs) {
          const std::uint32_t now = pros::millis();
          const std::uint32_t phaseElapsed = now - phaseStart;
          if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_X)) {
            result = "ABORTED";
            stopped = true;
            break;
          }

          if (now - lastSample >= driveSampleIntervalMs) {
            const bool writeTelemetry = now - lastLog >= driveTelemetryIntervalMs;
            for (int i = 0; i < 6; ++i) {
              readings[i] = readMotor(i);
              Stats &s = stats[i];
              const Reading &r = readings[i];
              s.maximumCurrent = std::max(s.maximumCurrent, r.current);
              s.maximumTemperature = std::max(s.maximumTemperature, r.temperature);
              s.faults |= r.faults;

              if (phaseElapsed >= driveAverageStartMs) {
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
                    "DRIVE_TEST_DATA,%u,%d,%s,%d,%d,%d,%u,%s,%d,%.1f,%.1f,%.1f,%d,%d,%.2f,%.2f,"
                    "%.3f,%.3f,%.1f,%.1f,%u\n",
                    now, phaseNumber, directionNames[directionIndex], targetPercent, target11W,
                    target5W, phaseElapsed, motorName(i), r.port, r.rpm, r.normalizedSpeed,
                    r.wheelRpm, r.current, r.voltage, r.electricalInput, r.power, r.torque,
                    r.wheelTorque, r.efficiency, r.temperature, r.faults);
              }

              if (r.overCurrent || r.temperature >= driveMaximumTemperature) {
                result = r.overCurrent ? "OVER_CURRENT" : "OVER_TEMPERATURE";
                stopped = true;
              }
            }
            lastSample = now;
            if (writeTelemetry) {
              lastLog = now;
            }
          }

          if (now - lastScreen >= screenIntervalMs) {
            pros::screen::print(pros::E_TEXT_SMALL, 0, "DRIVE %d/%d %3d%% %-3s 11:%d 5:%d X=STOP ",
                                phaseNumber, phaseCount, targetPercent,
                                directionIndex == 0 ? "FWD" : "REV", target11W, target5W);
            pros::screen::print(pros::E_TEXT_SMALL, 1, "Motor  WheelRPM    mA   ElecW Temp              ");
            for (int i = 0; i < 6; ++i) {
              const Reading &r = readings[i];
              pros::screen::print(pros::E_TEXT_SMALL, i + 2, "%s     %6.1f  %5d  %5.2f %4.1fC          ",
                                  motorName(i), r.wheelRpm, r.current, r.electricalInput, r.temperature);
            }
            lastScreen = now;
          }
          if (stopped) {
            break;
          }
          pros::delay(10);
        }

        stopDrive();
        double current11W = 0;
        double current5W = 0;
        double electrical11W = 0;
        double electrical5W = 0;
        double power11W = 0;
        double power5W = 0;
        double maximumTemperature = 0;
        double phaseWheelRpm = 0;
        for (const Stats &s : stats) {
          const double samples = s.samples == 0 ? 1 : s.samples;
          phaseWheelRpm += s.wheelRpm / samples;
        }
        phaseWheelRpm /= stats.size();

        for (int i = 0; i < 6; ++i) {
          const Stats &s = stats[i];
          const double samples = s.samples == 0 ? 1 : s.samples;
          const bool smallMotor = i == 2 || i == 5;
          const double averageWheelRpm = s.wheelRpm / samples;
          const double averageCurrent = s.current / samples;
          const double averageElectrical = s.electricalInput / samples;
          const double averagePower = s.power / samples;
          if (smallMotor) {
            current5W += averageCurrent;
            electrical5W += averageElectrical;
            power5W += averagePower;
          } else {
            current11W += averageCurrent;
            electrical11W += averageElectrical;
            power11W += averagePower;
          }
          maximumTemperature = std::max(maximumTemperature, s.maximumTemperature);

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
              "DRIVE_PHASE_RESULT,phase=%d,direction=%s,target_pct=%d,target_11W_rpm=%d,"
              "target_5W_rpm=%d,motor=%s,port=%d,"
              "samples=%d,avg_rpm=%.1f,avg_normalized_speed_pct=%.1f,avg_wheel_rpm=%.1f,"
              "avg_current_mA=%.0f,max_current_mA=%d,avg_voltage_mV=%.0f,avg_electrical_input_W=%.2f,"
              "avg_power_W=%.2f,avg_torque_Nm=%.3f,avg_wheel_torque_Nm=%.3f,avg_efficiency_pct=%.1f,"
              "start_temp_C=%.1f,end_temp_C=%.1f,max_temp_C=%.1f,faults=%u\n",
              phaseNumber, directionNames[directionIndex], targetPercent, target11W, target5W,
              motorName(i), readings[i].port, s.samples, s.rpm / samples, s.normalizedSpeed / samples,
              s.wheelRpm / samples, averageCurrent, s.maximumCurrent, s.voltage / samples,
              averageElectrical, averagePower, s.torque / samples, s.wheelTorque / samples,
              s.efficiency / samples, s.startTemperature, s.endTemperature, s.maximumTemperature,
              s.faults);
        }

        const double totalPower = power11W + power5W;
        logMessage(
            TELEMETRY,
            "DRIVE_PHASE_SUMMARY,phase=%d,direction=%s,target_pct=%d,target_11W_rpm=%d,"
            "target_5W_rpm=%d,current_11W_mA=%.0f,"
            "current_5W_mA=%.0f,electrical_11W_W=%.2f,electrical_5W_W=%.2f,power_11W_W=%.2f,"
            "power_5W_W=%.2f,power_5W_share_pct=%.1f,max_temp_C=%.1f,battery_mV=%d\n",
            phaseNumber, directionNames[directionIndex], targetPercent, target11W, target5W,
            current11W, current5W, electrical11W, electrical5W, power11W, power5W,
            totalPower > 0.01 ? power5W / totalPower * 100.0 : 0.0, maximumTemperature,
            pros::battery::get_voltage());
        logMessage(DEBUG,
                   "DRIVE_PHASE_STOP,phase=%d,direction=%s,target_pct=%d,reason=%s\n",
                   phaseNumber, directionNames[directionIndex], targetPercent,
                   stopped ? result : "COMPLETE");

        if (!stopped) {
          const std::uint32_t coastStart = pros::millis();
          while (pros::millis() - coastStart < driveCoastTimeMs) {
            if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_X)) {
              result = "ABORTED";
              stopped = true;
              break;
            }
            pros::screen::print(pros::E_TEXT_SMALL, 0, "DRIVE %2d/%d COAST                     ",
                                phaseNumber, phaseCount);
            pros::delay(10);
          }
        }
    }
  }

  stopDrive();
  logMessage(INFO, "\nDRIVE MOTOR STATUS - %s\n", result);
  logMessage(INFO,
             "Motor Port Type Gear Status SpeedErr AvgCurrent PeakCurrent InputW OutputW TempRise MaxTemp Fault\n");
  for (int i = 0; i < 6; ++i) {
    const MotorReport &report = motorReports[i];
    const double phases = report.poweredPhases == 0 ? 1 : report.poweredPhases;
    const int expectedRpm = (i == 2 || i == 5) ? 200 : 600;
    const bool gearingCorrect = report.detectedRpm == expectedRpm;
    const bool healthy = report.faults == pros::E_MOTOR_FAULT_NO_FAULTS &&
                         gearingCorrect &&
                         report.maximumSpeedError <= 5.0 &&
                         report.maximumTemperature < driveMaximumTemperature;
    logMessage(INFO, "%-5s %4d %-4s %4d %-6s %7.1f%% %8.2fA %9.2fA %6.2f %7.2f %+7.1fC %6.1fC %s\n",
               motorName(i), report.port, (i == 2 || i == 5) ? "5.5W" : "11W",
               report.detectedRpm, healthy ? "OK" : gearingCorrect ? "CHECK" : "CONFIG",
               report.maximumSpeedError,
               report.current / phases / 1000.0, report.maximumCurrent / 1000.0,
               report.electricalInput / phases, report.power / phases,
               report.endTemperature - report.startTemperature, report.maximumTemperature,
               motorFaultName(report.faults));
  }
  logMessage(INFO, "SpeedErr is the largest wheel-speed difference from the six-motor phase average.\n");
  logMessage(INFO, "AvgCurrent/InputW/OutputW use all normalized velocity phases.\n\n");

  logMessage(DEBUG, "DRIVE_TEST_STOP,time_ms=%u,reason=%s,elapsed_ms=%u,battery_mV=%d\n", pros::millis(), result,
             pros::millis() - start, pros::battery::get_voltage());
  pros::screen::erase();
  pros::screen::print(pros::E_TEXT_SMALL, 0, "DRIVE TEST %s - %d/%d PHASES             ", result,
                      phaseNumber, phaseCount);
  pros::screen::print(pros::E_TEXT_SMALL, 1, "Motor Gear Status Err  AvgA PeakA Temp Fault ");
  for (int i = 0; i < 6; ++i) {
    const MotorReport &report = motorReports[i];
    const double phases = report.poweredPhases == 0 ? 1 : report.poweredPhases;
    const int expectedRpm = (i == 2 || i == 5) ? 200 : 600;
    const bool gearingCorrect = report.detectedRpm == expectedRpm;
    const bool healthy = report.faults == pros::E_MOTOR_FAULT_NO_FAULTS &&
                         gearingCorrect &&
                         report.maximumSpeedError <= 5.0 &&
                         report.maximumTemperature < driveMaximumTemperature;
    pros::screen::print(pros::E_TEXT_SMALL, i + 2, "%s %3d %-6s %3.1f %4.2f %4.2f %2.0fC %-6s",
                        motorName(i), report.detectedRpm,
                        healthy ? "OK" : gearingCorrect ? "CHECK" : "CONFIG", report.maximumSpeedError,
                        report.current / phases / 1000.0, report.maximumCurrent / 1000.0,
                        report.maximumTemperature, motorFaultName(report.faults));
  }
  resultsVisible = true;
}

void CalibrationMode::runIndividualDriveTest() {
  struct DirectionResult {
    double rpm = 0;
    double current = 0;
    double torque = 0;
    double efficiency = 0;
    int timeToTarget = -1;
  };
  struct Result {
    DirectionResult direction[2];
    int peakCurrent = 0;
    double maximumTemperature = 0;
    std::uint32_t faults = 0;
    bool steadyOverCurrent = false;
    bool steadyOverTemperature = false;
  };

  std::array<pros::Motor, 6> motors{
      pros::Motor(leftDrive.get_port(0)), pros::Motor(leftDrive.get_port(1)), pros::Motor(leftDrive.get_port(2)),
      pros::Motor(rightDrive.get_port(0)), pros::Motor(rightDrive.get_port(1)), pros::Motor(rightDrive.get_port(2))};
  std::array<Result, 6> results{};
  const char *directionNames[2] = {"FORWARD", "REVERSE"};
  const std::uint32_t start = pros::millis();
  const char *testResult = "COMPLETE";
  bool stopped = false;
  int phase = 0;

  const auto stopAll = [&]() {
    for (pros::Motor &motor : motors) {
      motor.brake();
    }
  };

  cancelSpoolMovement();
  resultsVisible = false;
  stopAll();
  pros::screen::erase();
  logMessage(INFO,
             "DRIVE_INDIVIDUAL_START,time_ms=%u,pairs=3,phases=6,target_pct=%d,phase_ms=%u,"
             "coast_ms=%u,battery_mV=%d\n",
             start, individualDrivePercent, individualDriveTimeMs, individualDriveCoastMs,
             pros::battery::get_voltage());

  for (int pairIndex = 0; pairIndex < 3 && !stopped; ++pairIndex) {
    const int indexes[2] = {pairIndex, pairIndex + 3};
    const bool smallMotor = pairIndex == 2;
    const int targetRpm = (smallMotor ? 200 : 600) * individualDrivePercent / 100;

    for (int directionIndex = 0; directionIndex < 2 && !stopped; ++directionIndex) {
      ++phase;
      const int direction = directionIndex == 0 ? 1 : -1;
      int samples = 0;
      double rpmTotal[2] = {0, 0};
      double currentTotal[2] = {0, 0};
      double torqueTotal[2] = {0, 0};
      double efficiencyTotal[2] = {0, 0};
      const std::uint32_t phaseStart = pros::millis();

      stopAll();
      for (int motorIndex : indexes)
        motors[motorIndex].move_velocity(direction * targetRpm);
      logMessage(DEBUG,
                 "DRIVE_INDIVIDUAL_PHASE_START,phase=%d,left=%s,right=%s,direction=%s,target_rpm=%d\n",
                 phase, motorName(indexes[0]), motorName(indexes[1]),
                 directionNames[directionIndex], targetRpm);

      while (pros::millis() - phaseStart < individualDriveTimeMs) {
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_X)) {
          testResult = "ABORTED";
          stopped = true;
          break;
        }

        const std::uint32_t elapsed = pros::millis() - phaseStart;
        for (int side = 0; side < 2; ++side) {
          const int motorIndex = indexes[side];
          const double signedRpm = motors[motorIndex].get_actual_velocity();
          const double rpm = std::fabs(signedRpm);
          const int current = motors[motorIndex].get_current_draw();
          const double torque = std::fabs(motors[motorIndex].get_torque());
          const double efficiency = motors[motorIndex].get_efficiency();
          Result &result = results[motorIndex];
          result.peakCurrent = std::max(result.peakCurrent, current);
          result.maximumTemperature = std::max(result.maximumTemperature,
                                               motors[motorIndex].get_temperature());
          result.faults |= motors[motorIndex].get_faults();

          DirectionResult &directionResult = result.direction[directionIndex];
          if (directionResult.timeToTarget < 0 && signedRpm * direction >= targetRpm * 0.8) {
            directionResult.timeToTarget = elapsed;
          }
          if (elapsed >= individualDriveAverageStartMs) {
            rpmTotal[side] += rpm;
            currentTotal[side] += current;
            torqueTotal[side] += torque;
            efficiencyTotal[side] += efficiency;
            result.steadyOverCurrent |= motors[motorIndex].is_over_current() == 1;
            result.steadyOverTemperature |= motors[motorIndex].is_over_temp() == 1;
          }
        }
        if (elapsed >= individualDriveAverageStartMs)
          ++samples;

        pros::screen::print(pros::E_TEXT_SMALL, 0, "MOTOR TEST %d/6  X=STOP                    ", phase);
        pros::screen::print(pros::E_TEXT_SMALL, 1, "%s + %s  %s target:%d RPM              ",
                            motorName(indexes[0]), motorName(indexes[1]),
                            directionNames[directionIndex], targetRpm);
        pros::screen::print(pros::E_TEXT_SMALL, 2, "Left:%6.1f RPM %4d mA                    ",
                            std::fabs(motors[indexes[0]].get_actual_velocity()),
                            motors[indexes[0]].get_current_draw());
        pros::screen::print(pros::E_TEXT_SMALL, 3, "Right:%5.1f RPM %4d mA                    ",
                            std::fabs(motors[indexes[1]].get_actual_velocity()),
                            motors[indexes[1]].get_current_draw());
        pros::delay(10);
      }

      stopAll();
      const double divisor = samples == 0 ? 1 : samples;
      for (int side = 0; side < 2; ++side) {
        const int motorIndex = indexes[side];
        Result &result = results[motorIndex];
        DirectionResult &directionResult = result.direction[directionIndex];
        directionResult.rpm = rpmTotal[side] / divisor;
        directionResult.current = currentTotal[side] / divisor;
        directionResult.torque = torqueTotal[side] / divisor;
        directionResult.efficiency = efficiencyTotal[side] / divisor;
        logMessage(TELEMETRY,
                   "DRIVE_INDIVIDUAL_RESULT,phase=%d,motor=%s,port=%d,type=%s,direction=%s,target_rpm=%d,"
                   "avg_rpm=%.1f,target_pct=%.1f,time_to_80_ms=%d,avg_current_mA=%.0f,peak_current_mA=%d,"
                   "avg_torque_Nm=%.3f,avg_efficiency_pct=%.1f,max_temp_C=%.1f,"
                   "steady_over_current=%d,steady_over_temp=%d,observed_faults=%u\n",
                   phase, motorName(motorIndex), std::abs(int(motors[motorIndex].get_port())),
                   smallMotor ? "5.5W" : "11W", directionNames[directionIndex], targetRpm,
                   directionResult.rpm, directionResult.rpm / targetRpm * 100.0,
                   directionResult.timeToTarget, directionResult.current, result.peakCurrent,
                   directionResult.torque, directionResult.efficiency, result.maximumTemperature,
                   result.steadyOverCurrent, result.steadyOverTemperature, result.faults);
      }

      const std::uint32_t coastStart = pros::millis();
      while (!stopped && pros::millis() - coastStart < individualDriveCoastMs) {
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_X)) {
          testResult = "ABORTED";
          stopped = true;
        }
        pros::delay(10);
      }
    }
  }

  stopAll();
  logMessage(INFO, "\nINDIVIDUAL DRIVE MOTOR STATUS - %s\n", testResult);
  logMessage(INFO,
             "Motor Type Target  RPM F/R    Time80 F/R  Torque F/R   Efficiency F/R  AvgA PeakA Status Limit RawFault\n");
  pros::screen::erase();
  pros::screen::print(pros::E_TEXT_SMALL, 0, "INDIVIDUAL TEST %s                     ", testResult);
  pros::screen::print(pros::E_TEXT_SMALL, 1, "Motor RPM%% F/R  Torque F/R  Eff%% F/R Status  ");

  for (int i = 0; i < 6; ++i) {
    const bool smallMotor = i == 2 || i == 5;
    const int targetRpm = (smallMotor ? 200 : 600) * individualDrivePercent / 100;
    const Result &result = results[i];
    const DirectionResult &forward = result.direction[0];
    const DirectionResult &reverse = result.direction[1];
    const double forwardPercent = forward.rpm / targetRpm * 100.0;
    const double reversePercent = reverse.rpm / targetRpm * 100.0;
    const bool weak = forwardPercent < 80 || reversePercent < 80 ||
                      forward.timeToTarget < 0 || reverse.timeToTarget < 0;
    const bool limited = result.steadyOverCurrent || result.steadyOverTemperature;
    const char *status = weak ? "FAIL" : limited ? "CHECK" : "OK";
    const char *limit = result.steadyOverTemperature ? "HOT" : result.steadyOverCurrent ? "CURRENT" : "NONE";

    logMessage(INFO,
               "%-5s %-4s %6d %5.1f/%-5.1f %5d/%-5d %5.3f/%-5.3f %6.1f/%-6.1f %4.2f %5.2f %-6s %-7s %s\n",
               motorName(i), smallMotor ? "5.5W" : "11W", targetRpm, forward.rpm, reverse.rpm,
               forward.timeToTarget, reverse.timeToTarget, forward.torque, reverse.torque,
               forward.efficiency, reverse.efficiency,
               (forward.current + reverse.current) / 2000.0, result.peakCurrent / 1000.0,
               status, limit, motorFaultName(result.faults));
    pros::screen::print(pros::E_TEXT_SMALL, i + 2, "%s %3.0f/%-3.0f %4.2f/%-4.2f %3.0f/%-3.0f %-5s",
                        motorName(i), forwardPercent, reversePercent, forward.torque, reverse.torque,
                        forward.efficiency, reverse.efficiency, status);
  }

  logMessage(INFO, "F/R values are forward/reverse averages after the first %u ms.\n",
             individualDriveAverageStartMs);
  logMessage(DEBUG, "DRIVE_INDIVIDUAL_STOP,time_ms=%u,reason=%s,elapsed_ms=%u,battery_mV=%d\n",
             pros::millis(), testResult, pros::millis() - start, pros::battery::get_voltage());
  resultsVisible = true;
}

void CalibrationMode::showIdleScreen() {
  pros::screen::print(pros::E_TEXT_SMALL, 0, "CALIBRATION - SLOT 8                         ");
  pros::screen::print(pros::E_TEXT_SMALL, 1, "LEFT/RIGHT: move both lift spools             ");
  pros::screen::print(pros::E_TEXT_SMALL, 2, "LEFT+RIGHT: tension lift strings              ");
  pros::screen::print(pros::E_TEXT_SMALL, 3, "UP: 200 RPM lift cycle                        ");
  pros::screen::print(pros::E_TEXT_SMALL, 4, "DOWN: zero lift encoders  X: abort test       ");
  pros::screen::print(pros::E_TEXT_SMALL, 5, "A: sync test  Y: individual motor test        ");
  pros::screen::print(pros::E_TEXT_SMALL, 6, "Lift R:%7.1f  L:%7.1f  offset:%6.1f       ",
                      cascadeRight.get_position(), cascadeLeft.get_position(),
                      cascadeRight.get_position() - cascadeLeft.get_position());
  pros::screen::print(pros::E_TEXT_SMALL, 7, "Lift RPM R:%6.1f L:%6.1f  Battery:%d mV   ",
                      cascadeRight.get_actual_velocity(), cascadeLeft.get_actual_velocity(),
                      pros::battery::get_voltage());
}

#endif
