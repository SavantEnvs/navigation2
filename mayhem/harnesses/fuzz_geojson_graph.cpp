// Fuzzes the route server's graph file loader, nav2_route::GeoJsonGraphFileLoader::loadGraphFromFile:
// nlohmann JSON parse of a GeoJSON FeatureCollection, then Nav2's feature walk (Point nodes,
// MultiLineString edges, ids, coordinates, metadata, operations, edge costs) into the route Graph.
// The input is the .geojson file. The loader is default-constructed (configure() only sets a logger).
#include <cstddef>
#include <cstdint>
#include <exception>
#include <string>

#include "fuzz_common.hpp"
#include "nav2_route/plugins/graph_file_loaders/geojson_graph_file_loader.hpp"
#include "rcutils/logging.h"

extern "C" int LLVMFuzzerInitialize(int *, char ***)
{
  rcutils_logging_set_default_logger_level(RCUTILS_LOG_SEVERITY_FATAL);
  return 0;
}

extern "C" int LLVMFuzzerTestOneInput(const uint8_t * data, size_t size)
{
  const std::string path = nav2_fuzz::writeScratch("graph.geojson", data, size);
  nav2_route::GeoJsonGraphFileLoader loader;
  nav2_route::Graph graph;
  nav2_route::GraphToIDMap id_map;
  try {
    loader.loadGraphFromFile(graph, id_map, path);
  } catch (const std::exception &) {
    // The route server's GraphLoader wraps this call in the same catch: malformed graphs throw
    // nav2_core::NoValidGraph / nlohmann type and out-of-range errors.
  }
  return 0;
}
