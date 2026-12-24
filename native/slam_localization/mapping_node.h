// SPDX-License-Identifier: MulanPSL-2.0
#pragma once
#include <slam_toolbox/slam_toolbox_async.hpp>
#include "motion_gate.h"
#include <memory>

namespace mapping_slam {
// The upstream outer filter discards pure turns before Karto can check yaw.
// Keep the asynchronous mapping backend, including its graph restore services.
class MappingNode : public slam_toolbox::AsynchronousSlamToolbox {
 public:
  using AsynchronousSlamToolbox::AsynchronousSlamToolbox;

  void configure() override {
    AsynchronousSlamToolbox::configure();
    gate_ = std::make_unique<MotionGate>(AdmissionPolicy{
        get_parameter("minimum_travel_distance").as_double(),
        get_parameter("minimum_travel_heading").as_double(),
        minimum_time_interval_.nanoseconds(), throttle_scans_});
  }

  // Drain upstream workers while the node and Karto sensor registry are alive.
  // Call only after ROS shutdown. The base destructor joins remaining threads.
  void joinAfterShutdown() {
    for (auto &thread : threads_) if (thread->joinable()) thread->join();
    threads_.clear();
  }

 protected:
  void laserCallback(sensor_msgs::msg::LaserScan::ConstSharedPtr scan) override {
    {
      boost::mutex::scoped_lock map_lock(smapper_mutex_);
      boost::mutex::scoped_lock tf_lock(map_to_odom_mutex_);
      scan_header = scan->header;
    }
    karto::Pose2 pose;
    if (!pose_helper_->getOdomPose(pose, scan->header.stamp)) {
      RCLCPP_WARN(get_logger(), "No odometry transform for mapping scan");
      return;
    }
    auto *laser = getLaser(scan);
    if (!laser) {
      RCLCPP_WARN(get_logger(), "Unknown mapping laser %s", scan->header.frame_id.c_str());
      return;
    }
    const MotionSample sample{rclcpp::Time(scan->header.stamp).nanoseconds(),
        pose.GetX(), pose.GetY(), pose.GetHeading()};
    if (gate_->admit(sample, first_measurement_, isPaused(toolbox_types::NEW_MEASUREMENTS))) {
      first_measurement_ = false;
      addScan(laser, scan, pose);
    }
  }

 private:
  std::unique_ptr<MotionGate> gate_;
};
}  // namespace mapping_slam
