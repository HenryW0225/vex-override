#include "autons.h"
#include "barc/log.hpp"
#include "config.hpp"

namespace {

void logSkillsStep(const char *step) {
  const barc::Pose pose = chassis.getOdometry().getPose();
  logMessage(barc::TELEMETRY,
             "AUTON_STEP,t_ms=%u,name=%s,x=%.3f,y=%.3f,theta=%.3f,imu_deg=%.3f,vertical_cdeg=%d,"
             "horizontal_cdeg=%d,battery_mV=%d\n",
             overallStopwatch.get(), step, pose.x, pose.y, pose.theta, imu.get_scaled_rotation(),
             static_cast<int>(vertical.get_position()), static_cast<int>(horizontal.get_position()),
             pros::battery::get_voltage());
}

} // namespace

void auton::skills() {
 
}


