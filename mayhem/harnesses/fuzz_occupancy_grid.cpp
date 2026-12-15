// Fuzzes the occupancy-grid intake the costmap's static layer and filters run on a received map:
// a nav_msgs/OccupancyGrid deserialized from its CDR wire form (the bytes a DDS publisher sends),
// nav2::validateMsg on it, then nav2_costmap_2d::Costmap2D's OccupancyGrid constructor (cost
// interpretation of every cell) and the polygon / line / coordinate helpers on the resulting map.
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <exception>
#include <vector>

#include "geometry_msgs/msg/point.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_ros_common/validate_messages.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/serialization.hpp"
#include "rclcpp/serialized_message.hpp"
#include "rcutils/error_handling.h"
#include "rcutils/logging.h"

namespace
{
// Reads fixed-width values backwards from the end of the input; zero once it runs out.
struct Params
{
  const uint8_t * d;
  size_t n;
  Params(const uint8_t * data, size_t size)
  : d(data + (size < 48 ? 0 : size - 48)), n(size < 48 ? size : 48) {}
  uint8_t u8() {return n ? d[--n] : 0;}
  uint16_t u16()
  {
    const uint16_t lo = u8();
    return static_cast<uint16_t>(lo | (u8() << 8));
  }
};
}  // namespace

extern "C" int LLVMFuzzerInitialize(int *, char ***)
{
  rcutils_logging_set_default_logger_level(RCUTILS_LOG_SEVERITY_FATAL);
  return 0;
}

extern "C" int LLVMFuzzerTestOneInput(const uint8_t * data, size_t size)
{
  static rclcpp::Serialization<nav_msgs::msg::OccupancyGrid> ser;
  rclcpp::SerializedMessage wire(size);
  auto & raw = wire.get_rcl_serialized_message();
  if (size) {
    std::memcpy(raw.buffer, data, size);
  }
  raw.buffer_length = size;

  nav_msgs::msg::OccupancyGrid grid;
  try {
    ser.deserialize_message(&wire, &grid);
  } catch (const std::exception &) {
    rcutils_reset_error();
    return 0;  // not a valid CDR OccupancyGrid: rclcpp drops it before any callback runs
  }
  if (!nav2::validateMsg(grid)) {
    return 0;  // what StaticLayer::incomingMap / the costmap filters do with an invalid map
  }
  // Costmap2D allocates width*height cells; validateMsg guarantees data.size() matches it, and the
  // CDR data array itself bounds that product by the input size.
  nav2_costmap_2d::Costmap2D costmap(grid);
  const double res = grid.info.resolution;
  const double ox = grid.info.origin.position.x, oy = grid.info.origin.position.y;
  std::vector<geometry_msgs::msg::Point> poly(3);
  poly[0].x = ox; poly[0].y = oy;
  poly[1].x = ox + res * grid.info.width; poly[1].y = oy;
  poly[2].x = ox + res * grid.info.width / 2; poly[2].y = oy + res * grid.info.height;
  costmap.setConvexPolygonCost(poly, nav2_costmap_2d::LETHAL_OBSTACLE);
  unsigned int mx, my;
  if (costmap.worldToMap(poly[2].x, poly[2].y, mx, my)) {
    (void)costmap.getCost(mx, my);
  }
  // Second phase: the rest of Costmap2D's public geometry API on the decoded map, the calls the
  // costmap layers and planners make on a received grid. Their parameters come from the input's last
  // bytes (the CDR decoder above ignores trailing bytes, so every input still decodes the same way).
  Params p(data, size);
  const unsigned int sx = costmap.getSizeInCellsX(), sy = costmap.getSizeInCellsY();
  if (!sx || !sy) {
    return 0;
  }
  // These Costmap2D calls take cell coordinates on the map without checking them (their callers
  // get them from worldToMap or clamp them first): keep each inside [0, span] / [0, span).
  auto upto = [&](unsigned int span) {return p.u16() % (span + 1);};
  auto inmap = [&](unsigned int span) {return p.u16() % span;};

  // Map-coordinate polygon (3..6 vertices on the map): outline + convex fill rasterization.
  std::vector<nav2_costmap_2d::MapLocation> mpoly(3 + p.u8() % 4), cells;
  for (auto & v : mpoly) {
    v.x = inmap(sx);
    v.y = inmap(sy);
  }
  costmap.polygonOutlineCells(mpoly, cells);
  cells.clear();
  costmap.convexFillCells(mpoly, cells);

  // World-coordinate polygon: region lookup, overwrite, restore (what the keepout/clear code does).
  std::vector<geometry_msgs::msg::Point> wpoly(3 + p.u8() % 4);
  for (auto & pt : wpoly) {
    pt.x = ox + res * (static_cast<double>(p.u16()) - 1024.0) / 64.0;
    pt.y = oy + res * (static_cast<double>(p.u16()) - 1024.0) / 64.0;
  }
  std::vector<nav2_costmap_2d::MapLocation> region;
  if (costmap.getMapRegionOccupiedByPolygon(wpoly, region)) {
    costmap.setMapRegionOccupiedByPolygon(region, p.u8());
    costmap.restoreMapRegionOccupiedByPolygon(region);
  }
  (void)costmap.setConvexPolygonCost(wpoly, p.u8());

  // World <-> map conversions on an input-chosen point.
  const double wx = ox + res * (static_cast<double>(p.u16()) - 1024.0) / 8.0;
  const double wy = oy + res * (static_cast<double>(p.u16()) - 1024.0) / 8.0;
  int ix, iy;
  float fx, fy;
  costmap.worldToMapEnforceBounds(wx, wy, ix, iy);
  costmap.worldToMapNoBounds(wx, wy, ix, iy);
  (void)costmap.worldToMapContinuous(wx, wy, fx, fy);
  double rx, ry;
  if (costmap.worldToMap(wx, wy, mx, my)) {
    costmap.mapToWorld(mx, my, rx, ry);
    costmap.setCost(mx, my, p.u8());
    (void)costmap.getCost(costmap.getIndex(mx, my));
  }
  (void)costmap.cellDistance(res * p.u16() / 16.0);

  // Copy a window of the map into a second costmap (the costmap publisher / local costmap path),
  // then a cell-window copy back, then a rolling-window origin shift and a partial reset.
  nav2_costmap_2d::Costmap2D window;
  const double wox = ox + res * (static_cast<double>(p.u16()) - 1024.0) / 16.0;
  const double woy = oy + res * (static_cast<double>(p.u16()) - 1024.0) / 16.0;
  const double wsx = res * p.u16() / 16.0, wsy = res * p.u16() / 16.0;
  if (window.copyCostmapWindow(costmap, wox, woy, wsx, wsy)) {
    // copyWindow checks the window against both maps, given a lower <= upper window.
    const unsigned int wx0 = upto(window.getSizeInCellsX()), wy0 = upto(window.getSizeInCellsY());
    const unsigned int wxn = wx0 + upto(window.getSizeInCellsX() - wx0);
    const unsigned int wyn = wy0 + upto(window.getSizeInCellsY() - wy0);
    (void)costmap.copyWindow(window, wx0, wy0, wxn, wyn, upto(sx), upto(sy));
  }
  costmap.updateOrigin(
    ox + res * (static_cast<double>(p.u16()) - 32768.0) / 256.0,
    oy + res * (static_cast<double>(p.u16()) - 32768.0) / 256.0);
  const unsigned int x0 = upto(sx), y0 = upto(sy);
  costmap.resetMapToValue(x0, y0, x0 + upto(sx - x0), y0 + upto(sy - y0), p.u8());
  // Resize to at most the decoded map's own cell counts (no allocation beyond what the input bounds).
  const unsigned int nx = 1 + inmap(sx), ny = 1 + inmap(sy);
  costmap.resizeMap(nx, ny, res, wox, woy);
  const unsigned int rx0 = upto(nx), ry0 = upto(ny);
  costmap.resetMap(rx0, ry0, rx0 + upto(nx - rx0), ry0 + upto(ny - ry0));
  return 0;
}
