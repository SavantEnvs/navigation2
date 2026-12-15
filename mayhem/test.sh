#!/usr/bin/env bash
# mayhem/test.sh — run upstream's own gtest files for the code the harnesses fuzz (built by
# mayhem/build.sh with normal flags): nav2_util/test/test_array_parser.cpp (parseVVF known answers),
# nav2_map_server/test/unit/test_map_io.cpp (map load/save round trips against the committed test
# maps, map modes, thresholds, YAML parsing), nav2_ros_common/test/test_validation_messages.cpp,
# nav2_route/test/test_geojson_graph_file_loader.cpp, nav2_docking/opennav_docking/test/test_utils.cpp,
# nav2_costmap_2d/test/unit/copy_window_test.cpp, nav2_costmap_2d/test/integration/footprint_tests.cpp,
# nav2_costmap_2d/test/unit/costmap_conversion_test.cpp,
# nav2_costmap_2d/test/unit/footprint_collision_checker_test.cpp and
# nav2_costmap_2d/test/integration/test_costmap_subscriber.cpp (CostmapSubscriber, all 7 tests: they
# publish and spin in-process, so they need no launch file, map server or TF).
# Each suite runs in a fresh scratch dir (the GeoJSON tests write their graphs to the cwd).
# CTRF counts come from gtest's own summary lines.
set -uo pipefail
[ -n "${SOURCE_DATE_EPOCH:-}" ] || unset SOURCE_DATE_EPOCH
cd "$SRC"

emit_ctrf() {
  local tool="$1" passed="$2" failed="$3" skipped="${4:-0}" pending="${5:-0}" other="${6:-0}"
  local tests=$(( passed + failed + skipped + pending + other ))
  cat > "${CTRF_REPORT:-$SRC/ctrf-report.json}" <<JSON
{
  "results": {
    "tool": { "name": "$tool" },
    "summary": {
      "tests": $tests,
      "passed": $passed,
      "failed": $failed,
      "pending": $pending,
      "skipped": $skipped,
      "other": $other
    }
  }
}
JSON
  printf 'CTRF {"results":{"tool":{"name":"%s"},"summary":{"tests":%d,"passed":%d,"failed":%d,"pending":%d,"skipped":%d,"other":%d}}}\n' \
    "$tool" "$tests" "$passed" "$failed" "$pending" "$skipped" "$other"
  [ "$failed" -eq 0 ]
}

B="$SRC/mayhem/build/tests"
SUITES="test_array_parser test_map_io test_validation_messages test_geojson_graph_file_loader test_docking_utils copy_window_test footprint_tests costmap_conversion_test collision_footprint_test test_costmap_subscriber"
passed=0 failed=0 skipped=0
export ROS_LOG_DIR="${TMPDIR:-/tmp}/nav2-test-logs"
export AMENT_PREFIX_PATH="$B/ament${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
for s in $SUITES; do
  if [ ! -x "$B/$s" ]; then echo "missing test binary $B/$s (build.sh bug)" >&2; failed=$((failed+1)); continue; fi
  wd="$(mktemp -d "${TMPDIR:-/tmp}/nav2-test.XXXXXX")"
  out="$(cd "$wd" && "$B/$s" 2>&1)"; rc=$?
  rm -rf "$wd"
  echo "$out" | tail -n 3
  p=$(echo "$out" | sed -n 's/^\[  PASSED  \] \([0-9]*\) test.*/\1/p' | tail -1)
  f=$(echo "$out" | sed -n 's/^\[  FAILED  \] \([0-9]*\) test.*/\1/p' | tail -1)
  k=$(echo "$out" | sed -n 's/^\[  SKIPPED \] \([0-9]*\) test.*/\1/p' | tail -1)
  p=${p:-0}; f=${f:-0}; k=${k:-0}
  # No gtest summary, or a non-zero exit without counted failures => the suite itself failed.
  if [ "$p" -eq 0 ] && [ "$f" -eq 0 ]; then f=1; fi
  if [ "$rc" -ne 0 ] && [ "$f" -eq 0 ]; then f=1; fi
  passed=$((passed+p)); failed=$((failed+f)); skipped=$((skipped+k))
done
emit_ctrf "gtest" "$passed" "$failed" "$skipped"
