# syntax=docker/dockerfile:1.7
#
# Commit image for navigation2 (Nav2, the ROS 2 navigation stack).
#
# STANDALONE form: Nav2 targets ROS 2 rolling, which ships binaries for Ubuntu only, so the image starts
# from the official ros:rolling image (pinned by digest) instead of the Debian org base and replicates
# the org-base contract here: the mayhem/agent/sandbox identities, the build-contract ENV, clang with
# version-matched libFuzzer/ASan/UBSan runtimes, and LLVM's standalone fuzz driver
# (mayhem/StandaloneFuzzTargetMain.c, the same file the org base ships at /opt/mayhem).
# Mirrors savantenvs/rclcpp's integration.
FROM ros:rolling@sha256:302c8389cf66783fd1d00e66ee0a32b69d45a04efcfe25663c6b5f2845b3a7d4

ARG COMMIT
ARG REPO_URL
ARG SOURCE_DATE_EPOCH
ARG SANITIZER_FLAGS
ARG COVERAGE_FLAGS=
ARG MAYHEM_JOBS=

USER root
# clang + libclang-rt (libFuzzer/ASan/UBSan runtimes) and the apt dependencies of the Nav2 packages
# this integration builds (nav2_msgs, nav2_util, nav2_ros_common, nav2_map_server, nav2_costmap_2d,
# nav2_route, nav2_smac_planner's lattice motion table): everything resolves from the image afterwards, so build.sh runs offline.
RUN apt-get update \
 && DEBIAN_FRONTEND=noninteractive apt-get install -yq --no-install-recommends \
      clang-21 libclang-rt-21-dev lld-21 \
      libgraphicsmagick++1-dev libyaml-cpp-dev nlohmann-json3-dev libeigen3-dev \
      ros-rolling-rosidl-default-generators ros-rolling-geographic-msgs ros-rolling-map-msgs \
      ros-rolling-nav-msgs ros-rolling-std-srvs ros-rolling-rclcpp-lifecycle ros-rolling-rclcpp-action \
      ros-rolling-bondcpp ros-rolling-bond ros-rolling-pluginlib ros-rolling-tf2-ros ros-rolling-tf2-geometry-msgs \
      ros-rolling-tf2-sensor-msgs ros-rolling-message-filters ros-rolling-unique-identifier-msgs \
      ros-rolling-visualization-msgs ros-rolling-laser-geometry ros-rolling-angles ros-rolling-backward-ros ros-rolling-ompl python3-osrf-pycommon \
 && ln -sf /usr/bin/clang-21 /usr/local/bin/clang && ln -sf /usr/bin/clang++-21 /usr/local/bin/clang++ \
 && rm -rf /var/lib/apt/lists/*

# Identities (SPEC §4): Ubuntu ships an `ubuntu` user at uid 1000; replace it with `agent`.
RUN (userdel -r ubuntu 2>/dev/null || true) && (groupdel ubuntu 2>/dev/null || true) \
 && groupadd -g 1000 agent && useradd -m -u 1000 -g 1000 -s /bin/bash agent \
 && groupadd -g 2000 mayhem && useradd -m -u 2000 -g 2000 -s /bin/bash mayhem \
 && groupadd -g 10000 sandbox && useradd -M -u 10000 -g 10000 -s /usr/sbin/nologin sandbox \
 && mkdir -p /mayhem /opt/toolchains && chown 2000:2000 /mayhem

# Build contract (same as the org base) + the ROS environment /opt/ros/rolling/setup.bash exports, so
# every process (build, test, fuzz target) sees it without sourcing. The nav2_msgs that build.sh
# colcon-builds is installed under /mayhem/mayhem/build/msgs-install and is on the library path too.
ENV CC=clang CXX=clang++ \
    LIB_FUZZING_ENGINE=-fsanitize=fuzzer \
    SANITIZER_FLAGS="-fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer -g" \
    STANDALONE_FUZZ_MAIN=/mayhem/mayhem/StandaloneFuzzTargetMain.c \
    SRC=/mayhem \
    ROS_DISTRO=rolling ROS_VERSION=2 ROS_PYTHON_VERSION=3 \
    AMENT_PREFIX_PATH=/opt/ros/rolling \
    PYTHONPATH=/opt/ros/rolling/lib/python3.14/site-packages \
    LD_LIBRARY_PATH=/mayhem/mayhem/build/msgs-install/nav2_msgs/lib:/opt/ros/rolling/lib/x86_64-linux-gnu:/opt/ros/rolling/lib \
    PATH=/opt/ros/rolling/bin:/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin \
    ROS_AUTOMATIC_DISCOVERY_RANGE=OFF

ENTRYPOINT []
USER mayhem
WORKDIR /mayhem
COPY --chown=2000:2000 . /mayhem

RUN bash mayhem/build.sh

RUN if [ -f mayhem/test.sh ]; then bash mayhem/test.sh; else echo "no mayhem/test.sh"; fi

LABEL org.opencontainers.image.source="${REPO_URL}" \
      org.opencontainers.image.revision="${COMMIT}" \
      rlenv.tier="commit" \
      rlenv.source_date_epoch="${SOURCE_DATE_EPOCH}" \
      rlenv.user="mayhem"

USER mayhem
WORKDIR /mayhem
CMD ["bash"]
