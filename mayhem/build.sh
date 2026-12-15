#!/usr/bin/env bash
# mayhem/build.sh — build the Nav2 fuzz harnesses and the upstream unit tests used by test.sh.
#   1. nav2_common + nav2_msgs (rosidl-generated message headers/typesupport), colcon, normal flags
#      -> mayhem/build/msgs-install (message code is generated, not the fuzzed logic)
#   2. the fuzzed Nav2 sources (map_io, array_parser, footprint, costmap_2d, costmap_subscriber,
#      geojson graph loader, the Smac lattice motion table; the header-only dock database parser)
#      compiled with $SANITIZER_FLAGS + SanCov + DWARF 3, linked into each
#      harness (libFuzzer -> /mayhem/<fuzzer>, run-once driver -> /mayhem/<fuzzer>-standalone)
#   3. upstream gtest files for the fuzzed code (array parser, map I/O, message validation, GeoJSON
#      graph loader, dock database utils, Costmap2D copy window and OccupancyGrid conversion, footprint,
#      footprint collision checker, CostmapSubscriber) with normal flags
#      -> mayhem/build/tests, plus an ament index prefix (mayhem/build/tests/ament) that maps the
#      packages' share dirs onto their source test data for nav2::get_package_share_directory
# Everything resolves from the image (/opt/ros/rolling, apt -dev packages, /usr/src/googletest):
# no network. Re-runnable: colcon and the object rebuilds are idempotent.
set -euo pipefail
[ -n "${SOURCE_DATE_EPOCH:-}" ] || unset SOURCE_DATE_EPOCH
: "${SANITIZER_FLAGS=-fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer}"
: "${DEBUG_FLAGS:=-g -gdwarf-3}"
: "${CC:=clang}" ; : "${CXX:=clang++}" ; : "${LIB_FUZZING_ENGINE:=-fsanitize=fuzzer}"
: "${MAYHEM_JOBS:=$(nproc)}"
: "${COVERAGE_FLAGS=}"
: "${STANDALONE_FUZZ_MAIN:=$SRC/mayhem/StandaloneFuzzTargetMain.c}"
export SANITIZER_FLAGS DEBUG_FLAGS CC CXX LIB_FUZZING_ENGINE MAYHEM_JOBS COVERAGE_FLAGS

cd "$SRC"
set +u; source /opt/ros/rolling/setup.bash; set -u
B="$SRC/mayhem/build"
MSGS="$B/msgs-install"
mkdir -p "$B/obj" "$B/tests"

# 1) message packages. -Wno-invalid-offsetof: nav2_common's -Werror turns clang's warning on the
#    generated introspection typesupport into an error.
colcon --log-base "$B/log" build --base-paths nav2_common nav2_msgs \
  --build-base "$B/msgs" --install-base "$MSGS" --event-handlers console_direct- \
  --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release "-DCMAKE_CXX_FLAGS=-Wno-invalid-offsetof"

INC=""
for d in nav2_util nav2_ros_common nav2_costmap_2d nav2_map_server nav2_route nav2_core nav2_voxel_grid nav2_docking/opennav_docking nav2_docking/opennav_docking_core nav2_smac_planner; do
  INC="$INC -I$SRC/$d/include"
done
INC="$INC -I$MSGS/nav2_msgs/include/nav2_msgs"
for d in /opt/ros/rolling/include/*/; do INC="$INC -I$d"; done
INC="$INC -I/usr/include/eigen3 $(pkg-config --cflags GraphicsMagick++ yaml-cpp)"

ROSLIBS="-L$MSGS/nav2_msgs/lib -L/opt/ros/rolling/lib -L/opt/ros/rolling/lib/x86_64-linux-gnu \
  -Wl,--disable-new-dtags -Wl,-rpath,$MSGS/nav2_msgs/lib \
  -lnav2_msgs__rosidl_typesupport_cpp -lnav2_msgs__rosidl_typesupport_fastrtps_cpp \
  -lnav2_msgs__rosidl_typesupport_introspection_cpp -lnav2_msgs__rosidl_generator_c \
  -lrclcpp_lifecycle -lrcl_lifecycle -lrclcpp -lrcl -lrcl_yaml_param_parser -lrmw_implementation -lrmw \
  -lrcutils -lrcpputils -ltracetools -lrcl_logging_interface \
  -lrosidl_runtime_c -lrosidl_typesupport_cpp -lrosidl_typesupport_c -lrosidl_dynamic_typesupport \
  -lnav_msgs__rosidl_typesupport_cpp -lnav_msgs__rosidl_generator_c \
  -lgeometry_msgs__rosidl_typesupport_cpp -lgeometry_msgs__rosidl_generator_c \
  -lstd_msgs__rosidl_typesupport_cpp -lbuiltin_interfaces__rosidl_typesupport_cpp \
  -llifecycle_msgs__rosidl_typesupport_cpp -lrcl_interfaces__rosidl_typesupport_cpp \
  -lclass_loader -lconsole_bridge -ltf2 -lament_index_cpp \
  $(pkg-config --libs GraphicsMagick++ yaml-cpp) -lpthread -ldl"

SAN_COV=""
[ -n "$SANITIZER_FLAGS" ] && SAN_COV="-fsanitize=fuzzer-no-link"
FUZZ_CXXFLAGS="$SANITIZER_FLAGS $SAN_COV $DEBUG_FLAGS -O1 -std=c++20 -include iomanip -Wno-invalid-offsetof"

# 2) fuzzed Nav2 sources, instrumented
declare -A SRCS=(
  [map_io]=nav2_map_server/src/map_io.cpp
  [map_mode]=nav2_map_server/src/map_mode.cpp
  [array_parser]=nav2_util/src/array_parser.cpp
  [footprint]=nav2_costmap_2d/src/footprint.cpp
  [costmap_math]=nav2_costmap_2d/src/costmap_math.cpp
  [costmap_2d]=nav2_costmap_2d/src/costmap_2d.cpp
  [costmap_subscriber]=nav2_costmap_2d/src/costmap_subscriber.cpp
  [geojson]=nav2_route/src/plugins/graph_file_loaders/geojson_graph_file_loader.cpp
  [node_lattice]=nav2_smac_planner/src/node_lattice.cpp
)
# Background jobs: wait on each pid so a failed compile fails the script.
waitall() { local rc=0 p; for p in "${PIDS[@]}"; do wait "$p" || rc=1; done; PIDS=(); return $rc; }
PIDS=()
for k in "${!SRCS[@]}"; do
  $CXX $FUZZ_CXXFLAGS -ffunction-sections $INC -c "${SRCS[$k]}" -o "$B/obj/$k.o" & PIDS+=($!)
done
waitall
# LeakSanitizer off at build time (mayhem/lsan_off.cc, linked into every fuzz + standalone binary).
$CXX $SANITIZER_FLAGS $DEBUG_FLAGS -c mayhem/lsan_off.cc -o "$B/obj/lsan_off.o"
$CC $SANITIZER_FLAGS $DEBUG_FLAGS -c "$STANDALONE_FUZZ_MAIN" -o "$B/obj/standalone_main.o"

harness() {  # name harness.cpp objs...
  local name="$1" src="$2"; shift 2
  local objs=""
  for o in "$@"; do objs="$objs $B/obj/$o.o"; done
  $CXX $FUZZ_CXXFLAGS $INC -Imayhem/harnesses -c "mayhem/harnesses/$src" -o "$B/obj/h_$name.o"
  $CXX $SANITIZER_FLAGS $LIB_FUZZING_ENGINE $DEBUG_FLAGS "$B/obj/h_$name.o" $objs "$B/obj/lsan_off.o" \
    $ROSLIBS ${LDX:-} -o "$SRC/$name"
  $CXX $SANITIZER_FLAGS $DEBUG_FLAGS "$B/obj/h_$name.o" $objs "$B/obj/lsan_off.o" "$B/obj/standalone_main.o" \
    $ROSLIBS ${LDX:-} -o "$SRC/$name-standalone"
}
harness fuzz_footprint_string fuzz_footprint_string.cpp footprint costmap_math array_parser & PIDS+=($!)
harness fuzz_map_yaml fuzz_map_yaml.cpp map_io map_mode & PIDS+=($!)
harness fuzz_map_image fuzz_map_image.cpp map_io map_mode & PIDS+=($!)
harness fuzz_costmap_msg fuzz_costmap_msg.cpp costmap_subscriber costmap_2d & PIDS+=($!)
harness fuzz_occupancy_grid fuzz_occupancy_grid.cpp costmap_2d & PIDS+=($!)
harness fuzz_geojson_graph fuzz_geojson_graph.cpp geojson & PIDS+=($!)
harness fuzz_dock_db fuzz_dock_db.cpp & PIDS+=($!)
# node_lattice.cpp also defines the A* node's collision and heuristic methods, which call into the
# rest of the planner (collision checker, obstacle/distance heuristics -> the Costmap2DROS layer).
# The lattice file intake never reaches them: compile it with per-function sections and let the
# linker drop the unreferenced ones; the motion table and OMPL's state spaces stay linked. lld, because
# ld.bfd still reports the undefined symbols of the sections it discards.
LDX="-fuse-ld=lld -Wl,--gc-sections -lompl" harness fuzz_smac_lattice fuzz_smac_lattice.cpp node_lattice & PIDS+=($!)
waitall

# 3) upstream unit tests, normal flags (functional oracle for test.sh)
TEST_CXXFLAGS="-O1 -std=c++20 -include iomanip $COVERAGE_FLAGS -Wno-invalid-offsetof"
GT="-I/usr/src/googletest/googletest/include -I/usr/src/googletest/googletest"
$CXX $TEST_CXXFLAGS $GT -c /usr/src/googletest/googletest/src/gtest-all.cc -o "$B/tests/gtest-all.o"
$CXX $TEST_CXXFLAGS $INC $GT nav2_util/test/test_array_parser.cpp nav2_util/src/array_parser.cpp \
  "$B/tests/gtest-all.o" $ROSLIBS -o "$B/tests/test_array_parser"
$CXX $TEST_CXXFLAGS $INC $GT -Inav2_map_server/test -DTEST_DIRECTORY="\"$SRC/nav2_map_server/test\"" \
  nav2_map_server/test/unit/test_map_io.cpp nav2_map_server/test/test_constants.cpp \
  nav2_map_server/src/map_io.cpp nav2_map_server/src/map_mode.cpp \
  "$B/tests/gtest-all.o" $ROSLIBS -o "$B/tests/test_map_io"
# test_validation_messages.cpp has no main(): nav2_add_gtest links gtest_main for it.
$CXX $TEST_CXXFLAGS $GT -c /usr/src/googletest/googletest/src/gtest_main.cc -o "$B/tests/gtest_main.o"
$CXX $TEST_CXXFLAGS $INC $GT nav2_ros_common/test/test_validation_messages.cpp \
  "$B/tests/gtest-all.o" "$B/tests/gtest_main.o" $ROSLIBS -lsensor_msgs__rosidl_typesupport_cpp -o "$B/tests/test_validation_messages"
$CXX $TEST_CXXFLAGS $INC $GT nav2_route/test/test_geojson_graph_file_loader.cpp \
  nav2_route/src/plugins/graph_file_loaders/geojson_graph_file_loader.cpp \
  "$B/tests/gtest-all.o" $ROSLIBS -o "$B/tests/test_geojson_graph_file_loader"
$CXX $TEST_CXXFLAGS $INC $GT nav2_docking/opennav_docking/test/test_utils.cpp \
  "$B/tests/gtest-all.o" $ROSLIBS -o "$B/tests/test_docking_utils"
$CXX $TEST_CXXFLAGS $INC $GT nav2_costmap_2d/test/unit/copy_window_test.cpp nav2_costmap_2d/src/costmap_2d.cpp \
  "$B/tests/gtest-all.o" $ROSLIBS -o "$B/tests/copy_window_test"
$CXX $TEST_CXXFLAGS $INC $GT nav2_costmap_2d/test/integration/footprint_tests.cpp \
  nav2_costmap_2d/src/footprint.cpp nav2_costmap_2d/src/costmap_math.cpp nav2_util/src/array_parser.cpp \
  "$B/tests/gtest-all.o" $ROSLIBS -ltf2_ros -o "$B/tests/footprint_tests"

# costmap_conversion_test (Costmap2D(OccupancyGrid), the constructor fuzz-occupancy-grid drives) and
# collision_footprint_test (FootprintCollisionChecker over a Costmap2D; no main(), so gtest_main):
# upstream links both against nav2_costmap_2d_core only, no node/TF/lifecycle.
$CXX $TEST_CXXFLAGS $INC $GT nav2_costmap_2d/test/unit/costmap_conversion_test.cpp nav2_costmap_2d/src/costmap_2d.cpp \
  "$B/tests/gtest-all.o" $ROSLIBS -o "$B/tests/costmap_conversion_test"
$CXX $TEST_CXXFLAGS $INC $GT nav2_costmap_2d/test/unit/footprint_collision_checker_test.cpp \
  nav2_costmap_2d/src/footprint_collision_checker.cpp nav2_costmap_2d/src/costmap_2d.cpp \
  nav2_costmap_2d/src/footprint.cpp nav2_costmap_2d/src/costmap_math.cpp nav2_util/src/array_parser.cpp \
  "$B/tests/gtest-all.o" "$B/tests/gtest_main.o" $ROSLIBS -o "$B/tests/collision_footprint_test"

# test_costmap_subscriber (CostmapSubscriber, the code fuzz-costmap-msg drives): a nav2::LifecycleNode,
# the subscriber, a Costmap2D and a Costmap2DPublisher; no Costmap2DROS, no TF. It has its own main().
# The publisher's dynamic_cast<CostmapLayer*> needs the layer classes.
$CXX $TEST_CXXFLAGS $INC $GT nav2_costmap_2d/test/integration/test_costmap_subscriber.cpp \
  nav2_costmap_2d/src/costmap_subscriber.cpp nav2_costmap_2d/src/costmap_2d_publisher.cpp \
  nav2_costmap_2d/src/costmap_2d.cpp nav2_costmap_2d/src/costmap_layer.cpp nav2_costmap_2d/src/layer.cpp \
  nav2_costmap_2d/src/layered_costmap.cpp nav2_costmap_2d/src/footprint.cpp nav2_costmap_2d/src/costmap_math.cpp \
  nav2_util/src/array_parser.cpp \
  "$B/tests/gtest-all.o" $ROSLIBS -lmap_msgs__rosidl_typesupport_cpp -o "$B/tests/test_costmap_subscriber"

# ament index prefix for the tests that read installed test data (install(DIRECTORY ...) rules of
# nav2_route and opennav_docking), pointing at the same files in the source tree.
A="$B/tests/ament"
mkdir -p "$A/share/ament_index/resource_index/packages" "$A/share/nav2_route/test" "$A/share/opennav_docking"
touch "$A/share/ament_index/resource_index/packages/nav2_route" "$A/share/ament_index/resource_index/packages/opennav_docking"
ln -sfn "$SRC/nav2_route/graphs" "$A/share/nav2_route/graphs"
ln -sfn "$SRC/nav2_route/test/test_graphs" "$A/share/nav2_route/test/test_graphs"
ln -sfn "$SRC/nav2_docking/opennav_docking/test/dock_files" "$A/share/opennav_docking/dock_files"
