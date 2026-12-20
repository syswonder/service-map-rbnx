// SPDX-License-Identifier: MulanPSL-2.0
#pragma once
#include <slam_toolbox/slam_toolbox_localization.hpp>
#include "motion_gate.h"
#include <memory>

namespace mapping_slam {
// Package-owned admission policy around the installed localization library.
// Matching, graph loading, ROS services and output are inherited unchanged.
class LocalizationNode : public slam_toolbox::LocalizationSlamToolbox {
 public:
  explicit LocalizationNode(rclcpp::NodeOptions options) : LocalizationSlamToolbox(options) {}

  void configure() override {
    LocalizationSlamToolbox::configure();
    // Read ROS parameters in their declared SI units. Karto's heading getter
    // returns degrees in 2.6.10, so it must not be used as a radian threshold.
    gate_ = std::make_unique<MotionGate>(AdmissionPolicy{
        get_parameter("minimum_travel_distance").as_double(),
        get_parameter("minimum_travel_heading").as_double(),
        minimum_time_interval_.nanoseconds(), throttle_scans_});
  }

 protected:
  void laserCallback(sensor_msgs::msg::LaserScan::ConstSharedPtr scan) override {
    scan_header = scan->header;
    karto::Pose2 odometry;
    if (!pose_helper_->getOdomPose(odometry, scan->header.stamp)) {
      RCLCPP_WARN(get_logger(), "Scan has no odometry transform; skipping localization");
      return;
    }
    auto *sensor = getLaser(scan);
    if (!sensor) {
      RCLCPP_WARN(get_logger(), "Scan sensor %s could not be initialized", scan->header.frame_id.c_str());
      return;
    }
    const MotionSample sample{rclcpp::Time(scan->header.stamp).nanoseconds(),
        odometry.GetX(), odometry.GetY(), odometry.GetHeading()};
    if (gate_->admit(sample, first_measurement_, isPaused(toolbox_types::NEW_MEASUREMENTS))) {
      first_measurement_ = false;
      addScan(sensor, scan, odometry);
    }
  }
 private:
  std::unique_ptr<MotionGate> gate_;
};
}  // namespace mapping_slam
