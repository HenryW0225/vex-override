#include "barc/visionSensor.hpp"
#include "barc/chassis.hpp"
#include "barc/log.hpp"

using namespace barc;

// Vision sensor
VisionSensor::VisionSensor(pros::AIVision &sensor, double s_x, double s_y, double sensor_heading_offset)
    : sensor(sensor), s_x(s_x), s_y(s_y), sensor_heading_offset(sensor_heading_offset) {}

pros::AIVision &VisionSensor::getSensor() { return sensor; }

double VisionSensor::getOffsetX() { return s_x; }

double VisionSensor::getOffsetY() { return s_y; }

double VisionSensor::getSensorAngleOffset() { return sensor_heading_offset; }
