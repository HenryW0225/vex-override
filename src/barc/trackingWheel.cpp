#include "barc/trackingWheel.hpp"
#include "pros/abstract_motor.hpp"
#include "pros/error.h"
#include <cmath>

using namespace barc;

TrackingWheel::TrackingWheel(pros::Rotation *rotation, float diameter, float distance, float gearRatio)
    : rotation(rotation), diameter(diameter), distance(distance), gearRatio(gearRatio) {
  rotation->set_data_rate(5);
}

TrackingWheel::TrackingWheel(pros::MotorGroup *motors, float diameter, float distance, float rpm)
    : motors(motors), diameter(diameter), distance(distance), rpm(rpm) {
  motors->set_encoder_units_all(pros::MotorUnits::degrees);
}

TrackingWheel::TrackingWheel() : diameter(0), distance(0), rpm(0) {}

void TrackingWheel::reset() {
  if (rotation != nullptr)
    rotation->reset_position();
  if (motors != nullptr)
    motors->tare_position_all();

  totalDistance = 0;
  prevRotationDistance = std::nullopt;
  prevMotorDistances.clear();
}

float TrackingWheel::getOffset() { return distance; }

float TrackingWheel::getDistanceTraveled() {
  // external odometry
  if (this->rotation != nullptr) {
    const std::int32_t position = this->rotation->get_position();

    // PROS_ERR means the sensor is disconnected: freeze the distance and
    // re-anchor when it returns, since its position restarts after a reconnect
    if (position == PROS_ERR) {
      prevRotationDistance = std::nullopt;
      return totalDistance;
    }

    const float dist = (float(position) * this->diameter * M_PI / 36000) / this->gearRatio;
    if (prevRotationDistance.has_value())
      totalDistance += dist - *prevRotationDistance;
    prevRotationDistance = dist;
    return totalDistance;
  }

  // drivetrain encoders
  else if (this->motors != nullptr) {
    std::vector<pros::MotorGears> gearsets = this->motors->get_gearing_all();
    std::vector<double> positions = this->motors->get_position_all();

    if (prevMotorDistances.size() != positions.size())
      prevMotorDistances.assign(positions.size(), std::nullopt);

    // accumulate the average of the per-motor deltas; a disconnected motor
    // reads infinity (and restarts from zero on reconnect), so it is skipped
    // and re-anchored instead of corrupting the distance
    float deltaSum = 0;
    int deltaCount = 0;
    for (std::size_t i = 0; i < positions.size(); i++) {
      if (!std::isfinite(positions[i])) {
        prevMotorDistances[i] = std::nullopt;
        continue;
      }

      float in;
      switch (gearsets[i]) {
      case pros::MotorGears::red:
        in = 100;
        break;
      case pros::MotorGears::green:
        in = 200;
        break;
      case pros::MotorGears::blue:
        in = 600;
        break;
      default:
        in = 200;
        break;
      }

      const float dist = (positions[i] / 360) * (diameter * M_PI) * (rpm / in);
      if (prevMotorDistances[i].has_value()) {
        deltaSum += dist - *prevMotorDistances[i];
        deltaCount++;
      }
      prevMotorDistances[i] = dist;
    }

    if (deltaCount > 0)
      totalDistance += deltaSum / deltaCount;
    return totalDistance;
  }

  return 0;
}