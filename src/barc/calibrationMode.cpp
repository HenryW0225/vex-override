#include "barc/calibrationMode.hpp"

#if CALIBRATION_BUILD

#include "barc/calibrationDriveTest.hpp"
#include "barc/calibrationIndividualDriveTest.hpp"
#include "barc/calibrationLift.hpp"
#include "barc/chassis.hpp"
#include "barc/log.hpp"
#include "barc/piston.hpp"
#include "pros/rtos.hpp"
#include "pros/screen.hpp"

using namespace barc;

namespace {

constexpr int spoolMoveVoltage = 3000;
constexpr std::uint32_t spoolTensionDelayMs = 500;
constexpr std::uint32_t spoolTelemetryIntervalMs = 100;
constexpr std::uint32_t screenIntervalMs = 250;

} // namespace

CalibrationMode::CalibrationMode(pros::Controller &controller, Chassis &chassis,
                                 Piston &raisePiston,
                                 pros::MotorGroup &leftDrive,
                                 pros::MotorGroup &rightDrive,
                                 pros::Motor &cascadeLeft,
                                 pros::Motor &cascadeRight)
    : controller(controller), chassis(chassis), raisePiston(raisePiston),
      leftDrive(leftDrive), rightDrive(rightDrive), cascadeLeft(cascadeLeft),
      cascadeRight(cascadeRight) {}

void CalibrationMode::run() {
  cascadeLeft.brake();
  cascadeRight.brake();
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
             "up=LIFT_CYCLE_200RPM,down=ZERO_LIFT,x=ABORT,A=DRIVEBASE_HEALTH_TEST,Y=INDIVIDUAL_MOTOR_TEST,"
             "B=CLEAR_RESULT,"
             "spool_mV=%d,tension_delay_ms=%u,tension_mV=%d,tension_max_rpm=%.0f,tension_min_current_mA=%d,"
             "tension_confirm_ms=%d,tension_timeout_ms=%u,drive_5W_phase_ms=%u,drive_5W_coast_ms=%u,"
             "drive_11W_phase_ms=%u,drive_11W_coast_ms=%u,drive_command_mV=%d,"
             "individual_phase_ms=%u,individual_coast_ms=%u,individual_command_mV=%d\n",
             spoolMoveVoltage, spoolTensionDelayMs,
             calibration_lift::tensionVoltageMv,
             calibration_lift::tensionMaximumRpm,
             calibration_lift::tensionMinimumCurrentMa,
             calibration_lift::tensionConfirmCycles * 10,
             calibration_lift::tensionTimeoutMs,
             calibration_drive_test::smallMotorPhaseTimeMs,
             calibration_drive_test::smallMotorCoastTimeMs,
             calibration_drive_test::largeMotorPhaseTimeMs,
             calibration_drive_test::largeMotorCoastTimeMs,
             calibration_drive_test::commandVoltageMv,
             calibration_individual_drive_test::phaseTimeMs,
             calibration_individual_drive_test::coastTimeMs,
             calibration_individual_drive_test::commandVoltageMv);
  logMessage(TELEMETRY,
             "DRIVE_TEST_HEADER,time_ms,phase,group,direction,command_mV,expected_11W_rpm,expected_5W_rpm,phase_ms,motor,port,installed,rpm,"
             "normalized_speed_pct,wheel_rpm,current_mA,voltage_mV,electrical_input_W,power_W,"
             "torque_Nm,wheel_torque_Nm,efficiency_pct,temperature_C,faults\n");
  logMessage(TELEMETRY,
             "CALIBRATION_LIFT_HEADER,time_ms,cycle,elapsed_ms,phase,right_cmd,left_cmd,right_pos,left_pos,"
             "offset,right_rpm,left_rpm,right_current_mA,left_current_mA,right_torque_Nm,left_torque_Nm,"
             "right_temp_C,left_temp_C,battery_mV\n");

  std::uint32_t last = pros::millis();
  while (true) {
    const bool leftPressed =
        controller.get_digital(pros::E_CONTROLLER_DIGITAL_LEFT);
    const bool rightPressed =
        controller.get_digital(pros::E_CONTROLLER_DIGITAL_RIGHT);

    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_UP)) {
      runLiftCycle();
    } else if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
      runDriveTest();
    } else if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_Y)) {
      cancelSpoolMovement();
      resultsVisible = false;
      calibration_individual_drive_test::run(controller, leftDrive, rightDrive);
      resultsVisible = true;
    } else if (tensionChordActive) {
      if (!leftPressed && !rightPressed)
        tensionChordActive = false;
      updateSpools();
    } else if (leftPressed && rightPressed) {
      resultsVisible = false;
      tensionChordActive = true;
      startSpoolTension();
      updateSpools();
    } else if (leftPressed) {
      resultsVisible = false;
      moveSpools(-1);
    } else if (rightPressed) {
      resultsVisible = false;
      moveSpools(1);
    } else {
      updateSpools();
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
               pros::millis(), direction < 0 ? "LEFT" : "RIGHT",
               spoolMoveVoltage, cascadeRight.get_position(),
               cascadeLeft.get_position(),
               cascadeRight.get_position() - cascadeLeft.get_position());
  }

  spoolStage = SpoolStage::MOVING;
  spoolDirection = direction;
  spoolStageStart = pros::millis();
  cascadeRight.move_voltage(direction * spoolMoveVoltage);
  cascadeLeft.move_voltage(-direction * spoolMoveVoltage);

  if (pros::millis() - lastSpoolLog >= spoolTelemetryIntervalMs) {
    lastSpoolLog = pros::millis();
    logMessage(TELEMETRY,
               "CALIBRATION_SPOOL,%u,direction=%s,right_pos=%.1f,left_pos=%.1f,offset=%.1f,right_rpm=%.1f,"
               "left_rpm=%.1f,right_current_mA=%d,left_current_mA=%d\n",
               pros::millis(), direction < 0 ? "LEFT" : "RIGHT",
               cascadeRight.get_position(), cascadeLeft.get_position(),
               cascadeRight.get_position() - cascadeLeft.get_position(),
               cascadeRight.get_actual_velocity(), cascadeLeft.get_actual_velocity(),
               cascadeRight.get_current_draw(), cascadeLeft.get_current_draw());
  }
}

void CalibrationMode::updateSpools() {
  const std::uint32_t now = pros::millis();

  if (spoolStage == SpoolStage::MOVING) {
    cascadeLeft.brake();
    cascadeRight.brake();
    spoolStage = SpoolStage::WAITING;
    spoolStageStart = now;
    logMessage(DEBUG,
               "CALIBRATION_EVENT,%u,event=SPOOL_RELEASE,right_pos=%.1f,left_pos=%.1f,offset=%.1f\n",
               now, cascadeRight.get_position(), cascadeLeft.get_position(),
               cascadeRight.get_position() - cascadeLeft.get_position());
    return;
  }

  if (spoolStage == SpoolStage::WAITING) {
    cascadeLeft.brake();
    cascadeRight.brake();
    if (now - spoolStageStart >= spoolTensionDelayMs)
      startSpoolTension();
    return;
  }

  if (spoolStage == SpoolStage::TENSIONING) {
    const std::uint32_t elapsed = now - spoolStageStart;
    const bool checkResistance = elapsed >= calibration_lift::tensionGraceMs;
    const bool leftDone = calibration_lift::tensionMotor(
        cascadeLeft, leftResistanceCycles, checkResistance);
    const bool rightDone = calibration_lift::tensionMotor(
        cascadeRight, rightResistanceCycles, checkResistance);

    if (now - lastSpoolLog >= spoolTelemetryIntervalMs) {
      lastSpoolLog = now;
      logMessage(TELEMETRY,
                 "CALIBRATION_TENSION,%u,elapsed_ms=%u,right_done=%d,left_done=%d,right_pos=%.1f,left_pos=%.1f,"
                 "right_rpm=%.1f,left_rpm=%.1f,right_current_mA=%d,left_current_mA=%d\n",
                 now, elapsed, rightDone, leftDone, cascadeRight.get_position(),
                 cascadeLeft.get_position(), cascadeRight.get_actual_velocity(),
                 cascadeLeft.get_actual_velocity(), cascadeRight.get_current_draw(),
                 cascadeLeft.get_current_draw());
    }

    const bool timedOut = elapsed >= calibration_lift::tensionTimeoutMs;
    if ((leftDone && rightDone) || timedOut) {
      cascadeLeft.brake();
      cascadeRight.brake();
      spoolStage = SpoolStage::IDLE;
      spoolDirection = 0;
      logMessage(DEBUG,
                 "CALIBRATION_EVENT,%u,event=SPOOL_TENSION_DONE,reason=%s,right_done=%d,left_done=%d,"
                 "right_pos=%.1f,left_pos=%.1f,offset=%.1f\n",
                 now, leftDone && rightDone ? "CONTACT" : "TIMEOUT", rightDone,
                 leftDone, cascadeRight.get_position(), cascadeLeft.get_position(),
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
  leftResistanceCycles = rightResistanceCycles = 0;
  logMessage(DEBUG,
             "CALIBRATION_EVENT,%u,event=SPOOL_TENSION_START,mV=%d\n",
             spoolStageStart, calibration_lift::tensionVoltageMv);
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
  cascadeLeft.tare_position();
  cascadeRight.tare_position();
}

void CalibrationMode::runLiftCycle() {
  cancelSpoolMovement();
  resultsVisible = false;
  calibration_lift::runCycle(controller, raisePiston, cascadeLeft, cascadeRight,
                             liftCycleNumber);
  resultsVisible = true;
}

void CalibrationMode::runDriveTest() {
  cancelSpoolMovement();
  resultsVisible = false;
  calibration_drive_test::run(controller, leftDrive, rightDrive);
  resultsVisible = true;
}

void CalibrationMode::showIdleScreen() {
  pros::screen::print(pros::E_TEXT_SMALL, 0,
                      "CALIBRATION - SLOT 8                         ");
  pros::screen::print(pros::E_TEXT_SMALL, 1,
                      "LEFT/RIGHT: move both lift spools             ");
  pros::screen::print(pros::E_TEXT_SMALL, 2,
                      "LEFT+RIGHT: tension lift strings              ");
  pros::screen::print(pros::E_TEXT_SMALL, 3,
                      "UP: 200 RPM lift cycle                        ");
  pros::screen::print(pros::E_TEXT_SMALL, 4,
                      "DOWN: zero lift  X: abort  B: clear            ");
  pros::screen::print(pros::E_TEXT_SMALL, 5,
                      "A: drivebase health  Y: individual motors     ");
  pros::screen::print(pros::E_TEXT_SMALL, 6,
                      "WHEELS OFF GROUND BEFORE A OR Y               ");
  pros::screen::print(pros::E_TEXT_SMALL, 7,
                      "Lift R:%6.0f L:%6.0f off:%5.0f Bat:%d     ",
                      cascadeRight.get_position(), cascadeLeft.get_position(),
                      cascadeRight.get_position() - cascadeLeft.get_position(),
                      pros::battery::get_voltage());
}

#endif
