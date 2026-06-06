#include "barc/trackingWheel.hpp"
#include "pros/abstract_motor.hpp"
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
}

float TrackingWheel::getOffset() { return distance; }

float TrackingWheel::getDistanceTraveled() {
  // external odometry
  if (this->rotation != nullptr) {
    return (float(this->rotation->get_position()) * this->diameter * M_PI / 36000) / this->gearRatio;
  }

  // drivetrain encoders
  else if (this->motors != nullptr) {
    std::vector<pros::MotorGears> gearsets = this->motors->get_gearing_all();
    std::vector<double> positions = this->motors->get_position_all();
    std::vector<float> distances;

    for (int i = 0; i < this->motors->size(); i++) {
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
      distances.push_back((positions[i] / 360) * (diameter * M_PI) * (rpm / in));
    }

    float sum = 0;
    for (float distance : distances) {
      sum += distance;
    }

    return sum / distances.size();
  }

  return 0;
}