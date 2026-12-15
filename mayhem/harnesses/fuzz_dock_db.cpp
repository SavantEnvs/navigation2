// Fuzzes the docking server's dock database file, utils::parseDockFile: yaml-cpp
// load of the dock YAML, then Nav2's per-dock parsing (name, type, frame, pose array, id). The input
// is the YAML file. One nav2::LifecycleNode (only its logger is used) lives for the process; the
// DockMap is fresh per input.
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>

#include "fuzz_common.hpp"
#include "nav2_ros_common/lifecycle_node.hpp"
#include "opennav_docking/utils.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rcutils/logging.h"

namespace
{
nav2::LifecycleNode::SharedPtr g_node;
}

extern "C" int LLVMFuzzerInitialize(int *, char ***)
{
  rclcpp::init(0, nullptr);
  rcutils_logging_set_default_logger_level(RCUTILS_LOG_SEVERITY_FATAL);
  g_node = std::make_shared<nav2::LifecycleNode>("nav2_dock_db_fuzz");
  return 0;
}

extern "C" int LLVMFuzzerTestOneInput(const uint8_t * data, size_t size)
{
  const std::string path = nav2_fuzz::writeScratch("docks.yaml", data, size);
  DockMap docks;
  try {
    (void)utils::parseDockFile(path, g_node, docks);
  } catch (const YAML::Exception &) {
    // DockDatabase::getDockInstances wraps this call in a catch of yaml-cpp's conversion error.
  }
  return 0;
}
