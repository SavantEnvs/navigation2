// Fuzzes the map server's map loading entry point, nav2_map_server::loadMapFromYaml: the map YAML
// (yaml-cpp; image / resolution / origin / mode / negate / thresholds, "~" and relative-path
// expansion) and then loadMapFromFile on the image it names. The input is the YAML document. A small
// valid PGM map ("map.pgm", the upstream test map) is written once beside it so a relative
// `image: map.pgm` reaches the image conversion.
#include <cstddef>
#include <cstdint>
#include <string>

#include "fuzz_common.hpp"
#include "magick_limits.hpp"
#include "nav2_map_server/map_io.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rcutils/logging.h"

namespace
{
// 10x10 P5 PGM with the content of nav2_map_server/test/testmap.pgm's pattern.
const uint8_t kPgm[] =
  "P5\n10 10\n255\n"
  "\xfe\xfe\xfe\xfe\xfe\xfe\xfe\xfe\xfe\xfe"
  "\x00\x00\x00\x00\xfe\xfe\x00\x00\x00\xfe"
  "\x00\x00\x00\x00\xfe\xfe\x00\x00\x00\xfe"
  "\x00\xfe\xfe\xfe\xfe\xfe\xfe\xfe\xfe\xfe"
  "\x00\xfe\xfe\xfe\xfe\xfe\xfe\xfe\xfe\xfe"
  "\x00\xfe\xfe\xfe\xfe\xfe\x00\x00\xfe\xfe"
  "\x00\xfe\xfe\xfe\xfe\xfe\x00\x00\xfe\xfe"
  "\x00\xfe\xfe\xfe\xfe\xfe\x00\x00\xfe\xfe"
  "\x00\xfe\xfe\xfe\xfe\xfe\x00\x00\xfe\xfe"
  "\x00\xfe\xfe\xfe\xfe\xfe\xfe\xfe\xfe\xfe";
}  // namespace

extern "C" int LLVMFuzzerInitialize(int *, char ***)
{
  nav2_fuzz::limitMagick();
  rcutils_logging_set_default_logger_level(RCUTILS_LOG_SEVERITY_FATAL);
  nav2_fuzz::writeScratch("map.pgm", kPgm, sizeof(kPgm) - 1);
  return 0;
}

extern "C" int LLVMFuzzerTestOneInput(const uint8_t * data, size_t size)
{
  const std::string yaml = nav2_fuzz::writeScratch("map.yaml", data, size);
  nav_msgs::msg::OccupancyGrid map;
  // loadMapFromYaml reports every YAML / image / parameter error through its return status.
  (void)nav2_map_server::loadMapFromYaml(yaml, map);
  return 0;
}
