// Fuzzes the costmap topic consumer, nav2_costmap_2d::CostmapSubscriber: costmapCallback (with
// nav2::validateMsg, the check upstream added in 24d4c19e95 for a data size that disagrees with
// size_x * size_y), costmapUpdateCallback (row-wise patch copy), and getCostmap (Costmap2D
// allocation/resize and the copy of the message data into it). The input is decoded with
// FuzzedDataProvider into one Costmap message followed by CostmapUpdate messages, as a publisher on
// the costmap / costmap_updates topics would send them; nothing forces data.size() to match the
// declared dimensions. A fresh subscriber per input keeps inputs independent; one rclcpp node lives
// for the whole process.
#include <fuzzer/FuzzedDataProvider.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <memory>
#include <string>
#include <vector>

#include "nav2_costmap_2d/costmap_subscriber.hpp"
#include "nav2_msgs/msg/costmap.hpp"
#include "nav2_msgs/msg/costmap_update.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rcutils/logging.h"

namespace
{
rclcpp::Node::SharedPtr g_node;

// Padding the data up to the declared length is bounded: a costmap is at most kMaxPad cells here
// (4 Mi, 2048 x 2048), so one input never allocates gigabytes. Beyond it the data holds only the
// input's own bytes, so it disagrees with the declared size and the validator must reject it.
constexpr size_t kMaxPad = size_t{1} << 22;

std::vector<uint8_t> takeData(FuzzedDataProvider & fdp, size_t declared)
{
  // Mostly the declared length, sometimes a different one (the size the validator must reject).
  size_t n = declared;
  if (fdp.ConsumeBool()) {
    n = fdp.ConsumeIntegralInRange<size_t>(
      0, declared > kMaxPad ? SIZE_MAX : 4 * declared + 16);
  }
  std::vector<uint8_t> out = fdp.ConsumeBytes<uint8_t>(n);
  if (n <= kMaxPad) {
    out.resize(n, 0);
  }
  return out;
}

// A dimension: usually a small map, sometimes any uint32_t (reaches the validator's
// size_x * size_y overflow guard and the large-map paths).
uint32_t dimension(FuzzedDataProvider & fdp)
{
  return fdp.ConsumeBool() ? fdp.ConsumeIntegral<uint32_t>() :
         fdp.ConsumeIntegralInRange<uint32_t>(0, 300);
}

// Update offsets/sizes range a little past the map's own dimension, so both in-bounds patches and
// the out-of-bounds ones costmapUpdateCallback must reject are reachable.
uint32_t updateCoord(FuzzedDataProvider & fdp, uint32_t map_dim)
{
  const uint64_t bound = std::min<uint64_t>(uint64_t{map_dim} + 16, UINT32_MAX);
  return fdp.ConsumeIntegralInRange<uint32_t>(0, static_cast<uint32_t>(bound));
}
}  // namespace

extern "C" int LLVMFuzzerInitialize(int * argc, char *** argv)
{
  (void)argc; (void)argv;
  rclcpp::init(0, nullptr);
  rcutils_logging_set_default_logger_level(RCUTILS_LOG_SEVERITY_FATAL);
  g_node = std::make_shared<rclcpp::Node>("nav2_costmap_fuzz");
  return 0;
}

extern "C" int LLVMFuzzerTestOneInput(const uint8_t * data, size_t size)
{
  FuzzedDataProvider fdp(data, size);
  auto sub = std::make_unique<nav2_costmap_2d::CostmapSubscriber>(g_node, "costmap");

  auto msg = std::make_shared<nav2_msgs::msg::Costmap>();
  msg->header.frame_id = fdp.ConsumeBool() ? "map" : fdp.ConsumeRandomLengthString(16);
  msg->metadata.size_x = dimension(fdp);
  msg->metadata.size_y = dimension(fdp);
  msg->metadata.resolution = fdp.ConsumeFloatingPoint<float>();
  msg->metadata.origin.position.x = fdp.ConsumeFloatingPoint<double>();
  msg->metadata.origin.position.y = fdp.ConsumeFloatingPoint<double>();
  msg->metadata.origin.orientation.w = 1.0;
  msg->data = takeData(fdp, size_t{msg->metadata.size_x} * msg->metadata.size_y);
  sub->costmapCallback(msg);

  while (fdp.remaining_bytes() > 0) {
    if (fdp.ConsumeBool()) {
      try {
        (void)sub->getCostmap();
      } catch (const std::exception &) {
        // getCostmap throws until a costmap was received.
      }
    }
    auto upd = std::make_shared<nav2_msgs::msg::CostmapUpdate>();
    upd->header.frame_id = msg->header.frame_id;
    upd->x = updateCoord(fdp, msg->metadata.size_x);
    upd->y = updateCoord(fdp, msg->metadata.size_y);
    upd->size_x = updateCoord(fdp, msg->metadata.size_x);
    upd->size_y = updateCoord(fdp, msg->metadata.size_y);
    upd->data = takeData(fdp, size_t{upd->size_x} * upd->size_y);
    sub->costmapUpdateCallback(upd);
  }
  try {
    (void)sub->getCostmap();
  } catch (const std::exception &) {
  }
  return 0;
}
