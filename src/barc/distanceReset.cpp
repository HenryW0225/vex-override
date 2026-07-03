#include "barc/distanceReset.hpp"
#include "barc/chassis.hpp"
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

double DistanceSensor::calculatePosition(double imu_heading, double field_half_size) {
  double sensorReading = sensor.get() / MM_TO_INCHES;

  if (sensorReading < 0 || sensorReading > 200) {
    return -1; // Don't reset if reading is clearly garbage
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
  double actualPos = wallSign * (field_half_size - wallToCenter);

  return actualPos;
}

// DistanceReset
DistanceReset::DistanceReset(barc::DistanceSensor &front, barc::DistanceSensor &back, barc::DistanceSensor &left,
                             barc::DistanceSensor &right, double field_half_size)
    : front_sensor(front), back_sensor(back), left_sensor(left), right_sensor(right), field_half_size(field_half_size) {
}

void DistanceReset::resetPositionFront(barc::Chassis &chassis) {
  float offset = front_sensor.calculatePosition(chassis.getOdometry().getPose().theta, field_half_size);

  if (offset != -1) {
    chassis.getOdometry().setPose({chassis.getOdometry().getPose().x, offset, chassis.getOdometry().getPose().theta},
                                  false);
  }
}

void DistanceReset::resetPositionBack(barc::Chassis &chassis) {
  float offset = back_sensor.calculatePosition(chassis.getOdometry().getPose().theta, field_half_size);

  if (offset != -1) {
    chassis.getOdometry().setPose({chassis.getOdometry().getPose().x, offset, chassis.getOdometry().getPose().theta},
                                  false);
  }
}

void DistanceReset::resetPositionLeft(barc::Chassis &chassis) {
  float offset = left_sensor.calculatePosition(chassis.getOdometry().getPose().theta, field_half_size);

  if (offset != -1) {
    chassis.getOdometry().setPose({offset, chassis.getOdometry().getPose().y, chassis.getOdometry().getPose().theta},
                                  false);
  }
}

void DistanceReset::resetPositionRight(barc::Chassis &chassis) {
  float offset = right_sensor.calculatePosition(chassis.getOdometry().getPose().theta, field_half_size);

  if (offset != -1) {
    chassis.getOdometry().setPose({chassis.getOdometry().getPose().x, offset, chassis.getOdometry().getPose().theta},
                                  false);
  }
}