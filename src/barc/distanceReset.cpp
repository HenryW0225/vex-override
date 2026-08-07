#include "barc/distanceReset.hpp"
#include "barc/chassis.hpp"
#include "barc/log.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <optional>
#include <vector>

using namespace barc;

// constants
const double MM_TO_INCHES = 25.4;

// config constants
const double minSensorReading = 2.0;
const double minDistanceForConfidence = 7.88;
const double minDistanceForSize = 2.0;
const double minConfidence = 20.0;
const double minSizeOfObject = 60.0;
const double minChange = 0.25;
const double maxChange = 7.0;
double interpolationFactor = 0.4;

// DistanceSensor
DistanceSensor::DistanceSensor(pros::Distance &sensor, double s_x, double s_y, double sensor_heading_offset,
                               std::string name)
    : sensor(sensor), s_x(s_x), s_y(s_y), sensor_heading_offset(sensor_heading_offset), name(name) {}

pros::Distance &DistanceSensor::getSensor() { return sensor; }

double DistanceSensor::getOffsetX() { return s_x; }

double DistanceSensor::getOffsetY() { return s_y; }

double DistanceSensor::getSensorAngleOffset() { return sensor_heading_offset; }

std::optional<double> DistanceSensor::getValidReading(double field_half_size) {
  double sensorReading = (double)sensor.get() / MM_TO_INCHES;

  // Check if the sensor reading is a valid distance
  if (sensorReading < minSensorReading || sensorReading > field_half_size) {
    logMessage(DEBUG, "[OUT OF BOUNDS] Sensor reading %.2f. Not resetting position.\n", sensorReading);
    return std::nullopt;
  }

  // Check if sensor is confident in it's reading
  double confidence = (double)sensor.get_confidence();
  if (sensorReading > minDistanceForConfidence && confidence < minConfidence) {
    logMessage(DEBUG, "[CONFIDENCE LOW] Sensor confidence %.2f. Not resetting position.\n", confidence);
    return std::nullopt;
  } else if (confidence < minConfidence) {
    logMessage(DEBUG, "[NO CONFIDENCE READING] Too close to object.\n");
  }

  // Check using object size if the sensor is seeing a wall or not
  double sizeOfObject = (double)sensor.get_object_size();
  if (sizeOfObject > minDistanceForSize && sizeOfObject < minSizeOfObject) {
    logMessage(DEBUG, "[OBJECT TOO SMALL] Sensor object size %.2f. Not resetting position.\n", sizeOfObject);
    return std::nullopt;
  } else if (sizeOfObject < minDistanceForSize) {
    logMessage(DEBUG, "[NO SIZE READING] Too close to object.\n");
  }

  /*// Check using object velocity if the sensor is seeing a wall or not
  if (sensor.get_object_velocity() != 0) {
    logMessage(TRACE, "[OBJECT MOVING] Sensor object velocity %.2f. Not resetting position.\n",
  (double)sensor.get_object_velocity()); return;
  }*/

  return sensorReading;
}

void DistanceSensor::resetPositionWithReading(Odometry &odometry, double sensorReading, double imu_heading,
                                              double field_half_size) {
  logMessage(DEBUG, "[PROCEEDING WITH RESET] Sensor reading: %.2f in.\n", sensorReading);

  double sensor_heading_deg = sensor_heading_offset + imu_heading;

  double heading = fmod(sensor_heading_deg, 360.0);
  if (heading < 0) {
    heading += 360;
  }

  bool resettingX = false;
  double wallAngle = 0;
  double wallSign = 1.0;

  // Identify which wall we are looking at
  if (heading <= 45 || heading >= 315) {
    resettingX = false;
    wallAngle = 0;
    wallSign = 1.0;
  } // North (+Y)
  else if (heading > 45 && heading <= 135) {
    resettingX = true;
    wallAngle = 90;
    wallSign = 1.0;
  } // East (+X)
  else if (heading > 135 && heading <= 225) {
    resettingX = false;
    wallAngle = 180;
    wallSign = -1.0;
  } // South (-Y)
  else {
    resettingX = true;
    wallAngle = 270;
    wallSign = -1.0;
  } // West (-X)

  // Calculate the perpendicular distance from sensor to wall
  double angleErrorRad = (heading - wallAngle) * M_PI / 180.0;
  double perpendicularDistance = sensorReading * cos(angleErrorRad);

  // Convert robot heading to radians
  double thetaRad = imu_heading * M_PI / 180.0;
  double rotatedOffset;

  if (resettingX) {
    // Contribution of the sensor's X/Y physical position to the X-axis distance
    rotatedOffset = (s_x * cos(thetaRad)) + (s_y * sin(thetaRad));
  } else {
    // Contribution of the sensor's X/Y physical position to the Y-axis distance
    rotatedOffset = (-s_x * sin(thetaRad)) + (s_y * cos(thetaRad));
  }

  // Final Position Calculation
  double wallToCenter = perpendicularDistance + (wallSign * rotatedOffset);
  float actualPos = (float)wallSign * (field_half_size - wallToCenter);

  // Don't reset if the change is too small to avoid jittering
  Pose pose = odometry.getPose();
  double delta;
  if (resettingX) {
    delta = actualPos - pose.x;
    if (fabs(delta) > maxChange) {
      logMessage(DEBUG, "[DELTA TOO LARGE] (%.2f)\n", fabs(actualPos - pose.x));
      return;
    }
    if (fabs(delta) < minChange) {
      logMessage(DEBUG, "[DELTA TOO SMALL] (%.2f)\n", fabs(delta));
      return;
    }
  } else {
    delta = actualPos - pose.y;
    if (fabs(delta) > maxChange) {
      logMessage(DEBUG, "[DELTA TOO LARGE] (%.2f)\n", fabs(actualPos - pose.y));
      return;
    }
    if (fabs(delta) < minChange) {
      logMessage(DEBUG, "[DELTA TOO SMALL] (%.2f)\n", fabs(actualPos - pose.y));
      return;
    }
  }
  float scaledDelta = (float)delta * interpolationFactor;

  if (resettingX) {
    odometry.setPose({pose.x + scaledDelta, odometry.getPose().y, odometry.getPose().theta}, false);
    logMessage(DEBUG, "[%s] Resetting X to %.2f in. (delta: %.2f)\n", name.c_str(), pose.x + scaledDelta, scaledDelta);
  } else {
    odometry.setPose({odometry.getPose().x, pose.y + scaledDelta, odometry.getPose().theta}, false);
    logMessage(DEBUG, "[%s] Resetting Y to %.2f in. (delta: %.2f)\n", name.c_str(), pose.y + scaledDelta, scaledDelta);
  }
}

void DistanceSensor::resetPosition(Odometry &odometry, double imu_heading, double field_half_size) {
  logMessage(TRACE, "Starting distance reset for sensor: %s\n", name.c_str());

  std::optional<double> sensorReading = getValidReading(field_half_size);
  if (!sensorReading.has_value()) {
    return;
  }

  resetPositionWithReading(odometry, sensorReading.value(), imu_heading, field_half_size);
}

void DistanceSensor::resetPositionTask(Odometry &odometry, double imu_heading, double field_half_size) {
  logMessage(TRACE, "Starting distance reset for sensor: %s\n", name.c_str());

  double sensorReading = (double)sensor.get() / MM_TO_INCHES;

  // Check if the sensor reading is a valid distance
  if (sensorReading < minSensorReading || sensorReading > field_half_size) {
    logMessage(TRACE, "[OUT OF BOUNDS] Sensor reading %.2f. Not resetting position.\n", sensorReading);
    return;
  }

  // Check if sensor is confident in it's reading
  double confidence = (double)sensor.get_confidence();
  if (sensorReading > minDistanceForConfidence && confidence < minConfidence) {
    logMessage(TRACE, "[CONFIDENCE LOW] Sensor confidence %.2f. Not resetting position.\n", confidence);
    return;
  } else if (confidence < minConfidence) {
    logMessage(TRACE, "[NO CONFIDENCE] Sensor reading can't obtain confidence.\n");
  }

  // Check using object size if the sensor is seeing a wall or not
  double sizeOfObject = (double)sensor.get_object_size();
  if (sizeOfObject > minDistanceForSize && sizeOfObject < minSizeOfObject) {
    logMessage(TRACE, "[OBJECT TOO SMALL] Sensor object size %.2f. Not resetting position.\n", sizeOfObject);
    return;
  } else if (sizeOfObject < minDistanceForSize) {
    logMessage(TRACE, "[NO SIZE READING] Too close to object.\n");
  }

  /*// Check using object velocity if the sensor is seeing a wall or not
  if (sensor.get_object_velocity() != 0) {
    logMessage(TRACE, "[OBJECT MOVING] Sensor object velocity %.2f. Not resetting position.\n",
  (double)sensor.get_object_velocity()); return;
  }*/

  logMessage(TRACE, "[PROCEEDING WITH RESET] Sensor reading: %.2f in.\n", sensorReading);

  double sensor_heading_deg = sensor_heading_offset + imu_heading;

  double heading = fmod(sensor_heading_deg, 360.0);
  if (heading < 0) {
    heading += 360;
  }

  bool resettingX = false;
  double wallAngle = 0;
  double wallSign = 1.0;

  // Identify which wall we are looking at
  if (heading <= 45 || heading >= 315) {
    resettingX = false;
    wallAngle = 0;
    wallSign = 1.0;
  } // North (+Y)
  else if (heading > 45 && heading <= 135) {
    resettingX = true;
    wallAngle = 90;
    wallSign = 1.0;
  } // East (+X)
  else if (heading > 135 && heading <= 225) {
    resettingX = false;
    wallAngle = 180;
    wallSign = -1.0;
  } // South (-Y)
  else {
    resettingX = true;
    wallAngle = 270;
    wallSign = -1.0;
  } // West (-X)

  // Calculate the perpendicular distance from sensor to wall
  double angleErrorRad = (heading - wallAngle) * M_PI / 180.0;
  double perpendicularDistance = sensorReading * cos(angleErrorRad);

  // Convert robot heading to radians
  double thetaRad = imu_heading * M_PI / 180.0;
  double rotatedOffset;

  if (resettingX) {
    // Contribution of the sensor's X/Y physical position to the X-axis distance
    rotatedOffset = (s_x * cos(thetaRad)) + (s_y * sin(thetaRad));
  } else {
    // Contribution of the sensor's X/Y physical position to the Y-axis distance
    rotatedOffset = (-s_x * sin(thetaRad)) + (s_y * cos(thetaRad));
  }

  // Final Position Calculation
  double wallToCenter = perpendicularDistance + (wallSign * rotatedOffset);
  float actualPos = (float)wallSign * (field_half_size - wallToCenter);

  // Don't reset if the change is too small to avoid jittering
  Pose pose = odometry.getPose();
  double delta;
  if (resettingX) {
    delta = actualPos - pose.x;
    if (fabs(delta) > maxChange) {
      logMessage(TRACE, "[DELTA TOO LARGE] (%.2f)\n", fabs(actualPos - pose.x));
      return;
    }
    if (fabs(delta) < minChange) {
      logMessage(TRACE, "[DELTA TOO SMALL] (%.2f)\n", fabs(delta));
      return;
    }
  } else {
    delta = actualPos - pose.y;
    if (fabs(delta) > maxChange) {
      logMessage(TRACE, "[DELTA TOO LARGE] (%.2f)\n", fabs(actualPos - pose.y));
      return;
    }
    if (fabs(delta) < minChange) {
      logMessage(TRACE, "[DELTA TOO SMALL] (%.2f)\n", fabs(actualPos - pose.y));
      return;
    }
  }
  float scaledDelta = (float)delta * interpolationFactor;

  if (resettingX) {
    odometry.setPose({pose.x + scaledDelta, odometry.getPose().y, odometry.getPose().theta}, false);
    logMessage(TRACE, "[%s] Resetting X to %.2f in. (delta: %.2f)\n", name.c_str(), pose.x + scaledDelta, scaledDelta);
  } else {
    odometry.setPose({odometry.getPose().x, pose.y + scaledDelta, odometry.getPose().theta}, false);
    logMessage(TRACE, "[%s] Resetting Y to %.2f in. (delta: %.2f)\n", name.c_str(), pose.y + scaledDelta, scaledDelta);
  }
}

// DistanceReset
DistanceReset::DistanceReset(barc::DistanceSensor &front, barc::DistanceSensor &back, barc::DistanceSensor &left,
                             barc::DistanceSensor &right, double field_half_size)
    : front_sensor(front), back_sensor(back), left_sensor(left), right_sensor(right), field_half_size(field_half_size) {
}

void DistanceReset::resetPositionFront(barc::Chassis &chassis) {
  front_sensor.resetPosition(chassis.getOdometry(), chassis.getOdometry().getPose().theta, field_half_size);
}

void DistanceReset::resetPositionBack(barc::Chassis &chassis) {
  back_sensor.resetPosition(chassis.getOdometry(), chassis.getOdometry().getPose().theta, field_half_size);
}

void DistanceReset::resetPositionLeft(barc::Chassis &chassis) {
  left_sensor.resetPosition(chassis.getOdometry(), chassis.getOdometry().getPose().theta, field_half_size);
}

void DistanceReset::resetPositionRight(barc::Chassis &chassis) {
  right_sensor.resetPosition(chassis.getOdometry(), chassis.getOdometry().getPose().theta, field_half_size);
}

void DistanceReset::resetPositionFrontTask(barc::Chassis &chassis) {
  front_sensor.resetPositionTask(chassis.getOdometry(), chassis.getOdometry().getPose().theta, field_half_size);
}

void DistanceReset::resetPositionBackTask(barc::Chassis &chassis) {
  back_sensor.resetPositionTask(chassis.getOdometry(), chassis.getOdometry().getPose().theta, field_half_size);
}

void DistanceReset::resetPositionLeftTask(barc::Chassis &chassis) {
  left_sensor.resetPositionTask(chassis.getOdometry(), chassis.getOdometry().getPose().theta, field_half_size);
}

void DistanceReset::resetPositionRightTask(barc::Chassis &chassis) {
  right_sensor.resetPositionTask(chassis.getOdometry(), chassis.getOdometry().getPose().theta, field_half_size);
}

void DistanceReset::fullReset(barc::Chassis &chassis, barc::Odometry &odometry, bool useFront, bool useLeft,
                              bool useRight, bool useBack) {
  logMessage(DEBUG, "Performing full distance reset using selected sensors.\n");
  logMessage(DEBUG, "Position before reset: (%.2f, %.2f, %.2f)\n", odometry.getPose().x, odometry.getPose().y,
             odometry.getPose().theta);

  double beforeInterpolationFactor = interpolationFactor;
  interpolationFactor = 1.0;
  // Reset the position using each selected sensor.
  if (useFront) {
    logMessage(DEBUG, "Front -------------------------\n");
    resetPositionFront(chassis);
  }
  if (useBack) {
    logMessage(DEBUG, "Back -------------------------\n");
    resetPositionBack(chassis);
  }
  if (useLeft) {
    logMessage(DEBUG, "Left -------------------------\n");
    resetPositionLeft(chassis);
  }
  if (useRight) {
    logMessage(DEBUG, "Right -------------------------\n");
    resetPositionRight(chassis);
  }

  logMessage(DEBUG, "Position after reset: (%.2f, %.2f, %.2f)\n", odometry.getPose().x, odometry.getPose().y,
             odometry.getPose().theta);
  interpolationFactor = beforeInterpolationFactor;
}

// Returns the median of the readings. Assumes the vector is not empty.
static double medianOf(std::vector<double> readings) {
  std::sort(readings.begin(), readings.end());
  const std::size_t count = readings.size();
  if (count % 2 == 1) {
    return readings[count / 2];
  }
  return (readings[count / 2 - 1] + readings[count / 2]) / 2.0;
}

void DistanceReset::fullResetMedian(barc::Chassis &chassis, barc::Odometry &odometry, bool useFront, bool useLeft,
                                    bool useRight, bool useBack, int samples, int delayMs) {
  logMessage(DEBUG, "Performing median distance reset (%d samples, %d ms apart).\n", samples, delayMs);
  logMessage(DEBUG, "Position before reset: (%.2f, %.2f, %.2f)\n", odometry.getPose().x, odometry.getPose().y,
             odometry.getPose().theta);

  std::vector<double> frontReadings;
  std::vector<double> backReadings;
  std::vector<double> leftReadings;
  std::vector<double> rightReadings;

  // Sample every enabled sensor once per round, collecting the readings that
  // pass the validity checks. Invalid readings are simply skipped.
  for (int i = 0; i < samples; i++) {
    if (useFront) {
      if (std::optional<double> reading = front_sensor.getValidReading(field_half_size)) {
        frontReadings.push_back(reading.value());
      }
    }
    if (useBack) {
      if (std::optional<double> reading = back_sensor.getValidReading(field_half_size)) {
        backReadings.push_back(reading.value());
      }
    }
    if (useLeft) {
      if (std::optional<double> reading = left_sensor.getValidReading(field_half_size)) {
        leftReadings.push_back(reading.value());
      }
    }
    if (useRight) {
      if (std::optional<double> reading = right_sensor.getValidReading(field_half_size)) {
        rightReadings.push_back(reading.value());
      }
    }
    if (i < samples - 1) {
      pros::delay(delayMs);
    }
  }

  // Snap fully to the median estimate (no smoothing), matching fullReset().
  double beforeInterpolationFactor = interpolationFactor;
  interpolationFactor = 1.0;

  // The robot is stationary during a reset, so the heading does not change as
  // the applies below adjust X and Y.
  const double heading = chassis.getOdometry().getPose().theta;
  if (useFront && !frontReadings.empty()) {
    logMessage(DEBUG, "Front (median of %d) -------------------------\n", (int)frontReadings.size());
    front_sensor.resetPositionWithReading(chassis.getOdometry(), medianOf(frontReadings), heading, field_half_size);
  }
  if (useBack && !backReadings.empty()) {
    logMessage(DEBUG, "Back (median of %d) -------------------------\n", (int)backReadings.size());
    back_sensor.resetPositionWithReading(chassis.getOdometry(), medianOf(backReadings), heading, field_half_size);
  }
  if (useLeft && !leftReadings.empty()) {
    logMessage(DEBUG, "Left (median of %d) -------------------------\n", (int)leftReadings.size());
    left_sensor.resetPositionWithReading(chassis.getOdometry(), medianOf(leftReadings), heading, field_half_size);
  }
  if (useRight && !rightReadings.empty()) {
    logMessage(DEBUG, "Right (median of %d) -------------------------\n", (int)rightReadings.size());
    right_sensor.resetPositionWithReading(chassis.getOdometry(), medianOf(rightReadings), heading, field_half_size);
  }

  interpolationFactor = beforeInterpolationFactor;
  logMessage(DEBUG, "Position after reset: (%.2f, %.2f, %.2f)\n", odometry.getPose().x, odometry.getPose().y,
             odometry.getPose().theta);
}

void DistanceReset::fullResetTask(barc::Chassis &chassis, barc::Odometry &odometry) {
  logMessage(TRACE, "Performing full distance reset using all sensors.\n");
  logMessage(TRACE, "Position before reset: (%.2f, %.2f, %.2f)\n", odometry.getPose().x, odometry.getPose().y,
             odometry.getPose().theta);

  // Reset the position using each sensor
  logMessage(TRACE, "Front -------------------------\n");
  resetPositionFrontTask(chassis);
  logMessage(TRACE, "Back -------------------------\n");
  resetPositionBackTask(chassis);
  logMessage(TRACE, "Left -------------------------\n");
  resetPositionLeftTask(chassis);
  logMessage(TRACE, "Right -------------------------\n");
  resetPositionRightTask(chassis);
  logMessage(TRACE, "Overall -------------------------\n");

  logMessage(TRACE, "Position after reset: (%.2f, %.2f, %.2f)\n", odometry.getPose().x, odometry.getPose().y,
             odometry.getPose().theta);
}

void DistanceReset::run(barc::Chassis &chassis, barc::Odometry &odometry) {
  resetTask = new pros::Task{[&] {
    while (true) {
      fullResetTask(chassis, odometry);
      pros::delay(50);
    }
  }};
}
