// SPDX-License-Identifier: MulanPSL-2.0
#include "localization_node.h"
#include "sparse_chains.h"
#include <sys/resource.h>
#include <cstring>
#include <iostream>
#include <stdexcept>

int main(int argc, char **argv) {
  if (argc == 2 && std::strcmp(argv[1], "--verify-only") == 0) {
    std::cout << "slam-toolbox-2.6.10-heading-gate-v1+" << mapping_slam::sparse_chain_policy() << "\n";
    return 0;
  }
  rclcpp::init(argc, argv);
  {
    auto config = std::make_shared<rclcpp::Node>("slam_toolbox");
    const auto bytes = config->declare_parameter<int64_t>("stack_size_to_use", 40000000);
    if (bytes > 0) {
      rlimit limits;
      if (getrlimit(RLIMIT_STACK, &limits) != 0) throw std::runtime_error("cannot read stack limit");
      if (limits.rlim_cur < static_cast<rlim_t>(bytes)) {
        limits.rlim_cur = bytes;
        if (setrlimit(RLIMIT_STACK, &limits) != 0) throw std::runtime_error("cannot set stack limit");
      }
    }
  }
  auto node = std::make_shared<mapping_slam::LocalizationNode>(rclcpp::NodeOptions());
  RCLCPP_INFO(node->get_logger(), "Historical chain traversal: %s", mapping_slam::sparse_chain_policy());
  node->configure();
  node->loadPoseGraphByParams();
  RCLCPP_INFO(node->get_logger(), "Localization scan gate: translation OR heading; thresholds in metres/radians");
  rclcpp::spin(node->get_node_base_interface());
  rclcpp::shutdown();
  return 0;
}
