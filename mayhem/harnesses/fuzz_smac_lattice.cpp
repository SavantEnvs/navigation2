// Fuzzes the Smac state-lattice planner's motion-primitive file intake
// (nav2_smac_planner/src/node_lattice.cpp). The planner loads this JSON from its `lattice_filepath`
// parameter: SmacPlannerLattice::configure reads LatticeMotionTable::getLatticeMetadata, then
// NodeLattice::initMotionModel -> LatticeMotionTable::initMotionModel parses every primitive and
// builds the per-heading tables. The harness then does what the A* expansion does with them: the
// primitives at each heading bin (getMotionPrimitives) and the closest-bin lookup.
// The input is the lattice .json file, written to a private scratch dir.
#include <cstddef>
#include <cstdint>
#include <exception>
#include <string>

#include "fuzz_common.hpp"
#include "nav2_smac_planner/node_lattice.hpp"
#include "nav2_smac_planner/types.hpp"
#include "rcutils/logging.h"

extern "C" int LLVMFuzzerInitialize(int *, char ***)
{
  rcutils_logging_set_default_logger_level(RCUTILS_LOG_SEVERITY_FATAL);
  return 0;
}

extern "C" int LLVMFuzzerTestOneInput(const uint8_t * data, size_t size)
{
  const std::string path = nav2_fuzz::writeScratch("lattice.json", data, size);
  try {
    // SmacPlannerLattice::configure: metadata first (heading count, resolution, turning radius).
    nav2_smac_planner::LatticeMetadata meta =
      nav2_smac_planner::LatticeMotionTable::getLatticeMetadata(path);

    // Fresh table per input, as a freshly configured planner has.
    nav2_smac_planner::LatticeMotionTable table;
    nav2_smac_planner::SearchInfo info;
    info.lattice_filepath = path;
    info.allow_reverse_expansion = (meta.number_of_trajectories & 1u) != 0;
    info.minimum_turning_radius = meta.min_turning_radius;
    unsigned int size_x = 100;
    table.initMotionModel(size_x, info);

    // The expansion asks for the primitives at the node's heading bin, for bins the metadata declares.
    nav2_smac_planner::NodeLattice node(0, nullptr);
    for (unsigned int bin = 0; bin < table.num_angle_quantization && bin < 1024; ++bin) {
      node.pose.theta = bin;
      unsigned int dir_change = 0;
      (void)table.getMotionPrimitives(&node, dir_change);
      (void)table.getClosestAngularBin(static_cast<double>(bin) * 0.1);
    }
  } catch (const std::exception &) {
    // The planner's configure() lets these propagate to the lifecycle manager, which fails the
    // transition: nlohmann parse/type/out-of-range errors and "Could not open lattice file".
  }
  return 0;
}
