// Copyright 2026 TanLoc
// SPDX-License-Identifier: Apache-2.0

#include <algorithm>
#include <cmath>
#include <limits>
#include <mutex>

#include "nav2_core/exceptions.hpp"
#include "nav2_regulated_pure_pursuit_controller/regulated_pure_pursuit_controller.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace my_amr
{
class FeasibleRpp : public nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController
{
public:
  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & speed,
    nav2_core::GoalChecker * goal_checker) override
  {
    auto command = RegulatedPurePursuitController::computeVelocityCommands(pose, speed, goal_checker);

    std::lock_guard<std::mutex> parameters_lock(mutex_);
    std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> costmap_lock(*costmap_->getMutex());
    auto & linear = command.twist.linear.x;
    auto & angular = command.twist.angular.z;
    if (linear == 0.0 && angular == 0.0) {
      return command;
    }

    // The bridge also reserves 1 RPM of straight-drive trim below the 15 RPM ceiling.
    constexpr double rpm_per_mps = 60.0 / (2.0 * 3.141592653589793 * 0.0435);
    constexpr double half_track = 0.150;
    constexpr double reentry_rpm = 5.55;
    const double left = (linear - angular * half_track) * rpm_per_mps;
    const double right = (linear + angular * half_track) * rpm_per_mps;
    const double min_rpm = std::min(std::abs(left), std::abs(right));
    const double max_rpm = std::max(std::abs(left), std::abs(right));
    const double wheel_ceiling = left > 0.0 && right > 0.0 ? 14.0 : 15.0;
    if (min_rpm > 0.0 && min_rpm * std::min(1.0, wheel_ceiling / max_rpm) >= reentry_rpm) {
      return command;
    }

    const double factor = min_rpm == 0.0 ?
      std::numeric_limits<double>::infinity() : reentry_rpm / min_rpm;
    const double linear_ceiling = std::min(0.05, desired_linear_vel_);
    if (std::isfinite(factor) && factor * std::abs(linear) <= linear_ceiling &&
      factor * std::abs(angular) <= rotate_to_heading_angular_vel_ &&
      factor * max_rpm <= wheel_ceiling)
    {
      linear *= factor;
      angular *= factor;
    } else if (angular != 0.0) {
      // Turn toward the carrot until its curvature admits a feasible arc.
      linear = 0.0;
      angular = std::copysign(rotate_to_heading_angular_vel_, angular);
    } else {
      throw nav2_core::PlannerException("RPP cannot meet the AMR wheel floor at this speed limit");
    }

    // Check the actual command with the stock RPP projection. Use its entire
    // collision time horizon since this command may travel farther than the original.
    if (isCollisionImminent(pose, linear, angular, std::numeric_limits<double>::infinity())) {
      throw nav2_core::PlannerException("AMR feasible command detected collision ahead");
    }
    return command;
  }
};
}  // namespace my_amr

PLUGINLIB_EXPORT_CLASS(my_amr::FeasibleRpp, nav2_core::Controller)
