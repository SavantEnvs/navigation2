// Fuzzes the map image conversion, nav2_map_server::loadMapFromFile: the GraphicsMagick decode of the
// map image followed by Nav2's own pixel -> occupancy conversion (trinary / scale / raw modes, negate,
// free / occupied thresholds, alpha handling). The first 4 bytes choose the load parameters a map YAML
// would set and the file extension (pgm / png / bmp); the rest is the image file.
#include <cstddef>
#include <cstdint>
#include <exception>
#include <string>

#include "fuzz_common.hpp"
#include "magick_limits.hpp"
#include "nav2_map_server/map_io.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rcutils/logging.h"

extern "C" int LLVMFuzzerInitialize(int *, char ***)
{
  nav2_fuzz::limitMagick();
  rcutils_logging_set_default_logger_level(RCUTILS_LOG_SEVERITY_FATAL);
  return 0;
}

extern "C" int LLVMFuzzerTestOneInput(const uint8_t * data, size_t size)
{
  if (size < 4) {
    return -1;
  }
  static const char * const kExt[] = {"pgm", "png", "bmp"};
  nav2_map_server::LoadParameters p;
  p.mode = static_cast<nav2_map_server::MapMode>(data[0] % 3);
  p.negate = data[0] & 0x80;
  p.free_thresh = data[1] / 255.0;
  p.occupied_thresh = data[2] / 255.0;
  p.resolution = 0.05;
  p.origin = {1.0, -2.0, 0.5};
  p.image_file_name = nav2_fuzz::writeScratch(
    std::string("map.") + kExt[data[3] % 3], data + 4, size - 4);
  nav_msgs::msg::OccupancyGrid map;
  try {
    nav2_map_server::loadMapFromFile(p, map);
  } catch (const std::exception &) {
    // loadMapFromFile documents that it throws on an unreadable image.
  }
  return 0;
}
