// Fuzzes the robot footprint string parameter: nav2_costmap_2d::makeFootprintFromString, which runs
// nav2_util::parseVVF (the hand-written "[[x, y], ...]" parser), then the footprint geometry that
// consumes its result (padFootprint, calculateMinAndMaxDistances, transformFootprint, toPolygon).
// The same parser reads the collision monitor's polygon "points" parameter.
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/polygon_stamped.hpp"
#include "nav2_costmap_2d/footprint.hpp"
#include "nav2_util/array_parser.hpp"
#include "rcutils/logging.h"

extern "C" int LLVMFuzzerInitialize(int *, char ***)
{
  rcutils_logging_set_default_logger_level(RCUTILS_LOG_SEVERITY_FATAL);
  return 0;
}

extern "C" int LLVMFuzzerTestOneInput(const uint8_t * data, size_t size)
{
  const std::string input(reinterpret_cast<const char *>(data), size);

  std::string error;
  std::vector<std::vector<float>> vvf = nav2_util::parseVVF(input, error);
  (void)vvf;

  std::vector<geometry_msgs::msg::Point> footprint;
  if (!nav2_costmap_2d::makeFootprintFromString(input, footprint)) {
    return 0;
  }
  nav2_costmap_2d::padFootprint(footprint, 0.05);
  auto dists = nav2_costmap_2d::calculateMinAndMaxDistances(footprint);
  (void)dists;
  std::vector<geometry_msgs::msg::Point> oriented;
  nav2_costmap_2d::transformFootprint(1.0, -2.0, 0.7, footprint, oriented);
  geometry_msgs::msg::PolygonStamped stamped;
  nav2_costmap_2d::transformFootprint(1.0, -2.0, 0.7, footprint, stamped);
  geometry_msgs::msg::Polygon poly = nav2_costmap_2d::toPolygon(oriented);
  (void)nav2_costmap_2d::toPointVector(poly);
  return 0;
}
