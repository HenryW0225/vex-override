#include "barc/calibrationMode.hpp"

#if CALIBRATION_BUILD

#include "barc/calibrationDriveTest.hpp"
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
             "tension_confirm_ms=%d,tension_timeout_ms=%u,drive_5W_phase_ms=%u,drive_5W_coast_ms=%u,"
             "drive_11W_phase_ms=%u,drive_11W_coast_ms=%u,drive_command_mV=%d\n",
             spoolMoveVoltage, spoolTensionDelayMs, spoolTensionVoltage, spoolTensionMaximumRpm,
             spoolTensionMinimumCurrentMa, spoolTensionConfirmCycles * 10, spoolTensionTimeoutMs,
             calibration_drive_test::smallMotorPhaseTimeMs,
             calibration_drive_test::smallMotorCoastTimeMs,
             calibration_drive_test::largeMotorPhaseTimeMs,
             calibration_drive_test::largeMotorCoastTimeMs,
             calibration_drive_test::commandVoltageMv);
  logMessage(TELEMETRY,
             "DRIVE_TEST_HEADER,time_ms,phase,group,direction,command_mV,expected_11W_rpm,expected_5W_rpm,phase_ms,motor,port,rpm,"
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
  cancelSpoolMovement();
  resultsVisible = false;
  calibration_drive_test::run(controller, leftDrive, rightDrive);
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
