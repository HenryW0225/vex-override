#pragma once
#include "odom.hpp"
#include "pros/distance.hpp"

namespace barc {

bool distanceResetFront(Odometry &odom, pros::Distance &distance);
bool distanceResetLeft(Odometry &odom, pros::Distance &distance);
bool distanceResetRight(Odometry &odom, pros::Distance &distance);
bool angleResetRight(Odometry &odom, pros::Distance &distanceFront, pros::Distance &distanceBack);
bool resetRight(Odometry &odom, pros::Distance &distanceFront, pros::Distance &distanceBack);

} // namespace barc