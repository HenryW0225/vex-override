#include "barc/distanceReset.hpp"
#include "barc/chassis.hpp"
#include "barc/log.hpp"
#include <cmath>

using namespace barc;

const double MM_TO_INCHES = 25.4;

// DistanceSensor
DistanceSensor::DistanceSensor(pros::Distance &sensor, double s_x, double s_y, double sensor_heading_offset)
    : sensor(sensor), s_x(s_x), s_y(s_y), sensor_heading_offset(sensor_heading_offset) {}

pros::Distance &DistanceSensor::getSensor() { return sensor; }

double DistanceSensor::getOffsetX() { return s_x; }

double DistanceSensor::getOffsetY() { return s_y; }

double DistanceSensor::getSensorAngleOffset() { return sensor_heading_offset; }

void DistanceSensor::resetPosition(Odometry &odometry, double imu_heading, double field_half_size) {
  float sensorReading = (float)sensor.get() / MM_TO_INCHES;

  logMessage(DEBUG, "[Inches] Sensor reading: %.2f in\n", sensorReading);

  if (sensorReading < 0 || sensorReading > 200) {
    return; // Don't reset if reading is clearly garbage
  }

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
  float actualPos = (float)(wallSign * (field_half_size - wallToCenter));

  logMessage(DEBUG, "Resetting %s to %.2f in\n", resettingX ? "X" : "Y", actualPos);

  if (resettingX) {
    odometry.setPose({actualPos, odometry.getPose().y, odometry.getPose().theta}, false);
  } else {
    odometry.setPose({odometry.getPose().x, actualPos, odometry.getPose().theta}, false);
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