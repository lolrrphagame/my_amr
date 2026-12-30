// Copyright 2026 TanLoc
// SPDX-License-Identifier: Apache-2.0

#include <algorithm>
#include <cmath>
#include <limits>
#include <mutex>

#include "nav2_core/exceptions.hpp"
#include "nav2_regulated_pure_pursuit_controller/regulated_pure_pursuit_controller.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/utils.h"

namespace my_amr
{
class FeasibleRpp : public nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController
{
public:
  void setPlan(const nav_msgs::msg::Path & path) override
  {
    final_heading_ = false;
    RegulatedPurePursuitController::setPlan(path);
  }

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & speed,
    nav2_core::GoalChecker * goal_checker) override
  {
    geometry_msgs::msg::TwistStamped command;
    command.header = pose.header;
    bool final_heading = false;
    {
      std::lock_guard<std::mutex> parameters_lock(mutex_);
      // Humble supplies the latest transform, which can be cached after
      // encoder updates stop. Validate the pose actually used by this cycle.
      const rclcpp::Time measured_at(pose.header.stamp, clock_->get_clock_type());
      const auto age = clock_->now() - measured_at;
      const auto clock_skew = rclcpp::Duration::from_seconds(0.02);
      if (measured_at.nanoseconds() == 0 || age + clock_skew < rclcpp::Duration(0, 0) ||
        age + clock_skew > rclcpp::Duration(transform_tolerance_))
      {
        throw nav2_core::PlannerException("AMR encoder pose is stale or has an invalid timestamp");
      }
      geometry_msgs::msg::Pose xy_tolerance;
      geometry_msgs::msg::Twist velocity_tolerance;
      if (use_rotate_to_heading_ && !global_plan_.poses.empty() && goal_checker &&
        goal_checker->getTolerances(xy_tolerance, velocity_tolerance))
      {
        auto endpoint = global_plan_.poses.back();
        endpoint.header = global_plan_.header;
        endpoint.header.stamp = pose.header.stamp;
        geometry_msgs::msg::PoseStamped goal;
        if (!transformPose(pose.header.frame_id, endpoint, goal)) {
          throw nav2_core::PlannerException("Cannot transform the AMR path endpoint");
        }
        const double distance = std::hypot(
          goal.pose.position.x - pose.pose.position.x, goal.pose.position.y - pose.pose.position.y);
        final_heading_ = final_heading_ || distance <= xy_tolerance.position.x;
        final_heading = final_heading_;
        if (final_heading) {
          if (goal_checker->isGoalReached(pose.pose, goal.pose, speed)) {
            return command;
          }
          const double delta = tf2::getYaw(goal.pose.orientation) - tf2::getYaw(pose.pose.orientation);
          const double angle = std::atan2(std::sin(delta), std::cos(delta));
          rotateToHeading(command.twist.linear.x, command.twist.angular.z, angle, speed);
        }
      }
    }
    if (!final_heading) {
      // Stock RPP leaves an in-place rotation as soon as the error drops below
      // the angle that started it. The wheel floor then limits steering, the
      // error grows again and rotation restarts. Every change between rotation
      // and translation costs a measured STOP of over a second, so finish the
      // rotation once it has started.
      const auto now = clock_->now();
      if (last_command_.nanoseconds() == 0 || now - last_command_ > rclcpp::Duration::from_seconds(0.5)) {
        rotating_ = false;
      }
      last_command_ = now;
      const RotationExit rotation_exit(mutex_, rotate_to_heading_min_angle_, rotating_);
      command = RegulatedPurePursuitController::computeVelocityCommands(pose, speed, goal_checker);
      rotating_ = command.twist.linear.x == 0.0 && command.twist.angular.z != 0.0;
    }

    std::lock_guard<std::mutex> parameters_lock(mutex_);
    auto & linear = command.twist.linear.x;
    auto & angular = command.twist.angular.z;
    if (linear == 0.0 && angular == 0.0) {
      return command;
    }
    const double original_linear = linear;
    const double original_angular = angular;

    constexpr double rpm_per_mps = 60.0 / (2.0 * 3.141592653589793 * 0.0435);
    constexpr double half_track = 0.150;
    constexpr double wheel_floor = 5.55 / rpm_per_mps;
    if (linear == 0.0) {
      // Preserve stock RPP rotation. Its output can be below the motor floor.
      const double min_turn = wheel_floor / half_track;
      if (rotate_to_heading_angular_vel_ < min_turn) {
        throw nav2_core::PlannerException("AMR rotation speed is below the wheel floor");
      }
      angular = std::copysign(
        std::clamp(std::abs(angular), min_turn, rotate_to_heading_angular_vel_), angular);
    } else {
      // Fit a feasible arc while keeping both wheels moving in the translation
      // direction. Saturating steering avoids an extra in-place turn and STOP.
      const double linear_ceiling = std::min(0.05, desired_linear_vel_);
      if (linear_ceiling < wheel_floor) {
        throw nav2_core::PlannerException("RPP cannot meet the AMR wheel floor at this speed limit");
      }
      const double speed_magnitude = std::clamp(std::abs(linear), wheel_floor, linear_ceiling);
      // The bridge reserves 1 RPM of forward trim from the 15 RPM wheel ceiling.
      const double wheel_ceiling = (linear > 0.0 ? 14.0 : 15.0) / rpm_per_mps;
      const double steering_limit = std::min(
        speed_magnitude - wheel_floor, wheel_ceiling - speed_magnitude) / half_track;
      linear = std::copysign(speed_magnitude, linear);
      angular = std::clamp(angular, -steering_limit, steering_limit);
    }

    if (final_heading || linear != original_linear || angular != original_angular) {
      std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> costmap_lock(*costmap_->getMutex());
      if (isCollisionImminent(pose, linear, angular, std::numeric_limits<double>::infinity())) {
        throw nav2_core::PlannerException("AMR feasible command detected collision ahead");
      }
    }
    return command;
  }

private:
  /// Lower the rotation threshold for one control cycle, also if that cycle throws.
  class RotationExit
  {
  public:
    RotationExit(std::mutex & mutex, double & angle, bool rotating)
    : mutex_(mutex), angle_(angle), rotating_(rotating)
    {
      std::lock_guard<std::mutex> lock(mutex_);
      configured_ = angle_;
      if (rotating_) {
        angle_ = std::min(configured_, 0.10);
      }
    }
    ~RotationExit()
    {
      if (rotating_) {
        std::lock_guard<std::mutex> lock(mutex_);
        angle_ = configured_;
      }
    }

  private:
    std::mutex & mutex_;
    double & angle_;
    const bool rotating_;
    double configured_;
  };

  bool final_heading_{false};
  bool rotating_{false};
  rclcpp::Time last_command_{0, 0, RCL_ROS_TIME};
};
}  // namespace my_amr

PLUGINLIB_EXPORT_CLASS(my_amr::FeasibleRpp, nav2_core::Controller)
