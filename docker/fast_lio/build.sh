#!/usr/bin/env bash
# Build FAST-LIO2 (roadmap R3.1, agreed) into PREFIX, for LIO on the simulated Mid-360S:
#   docker/fast_lio/build.sh /opt/fast_lio      # the dev image (Dockerfile)
# then: source PREFIX/setup.bash (the entry point does). Needs livox_ros_driver2's
# messages sourced first (/opt/livox_msgs) and ros-jazzy-pcl-ros.
#
# FAST-LIO2 is GPL-2.0 (hku-mars/FAST_LIO, LICENSE). GDN's code isn't. So it is built
# here in the image, not in gdn_workspace, runs as its own ROS node (fastlio_mapping),
# and GDN only ever reads the nav_msgs/Odometry it publishes (R3.2). No GDN code links
# to it or includes its headers (agreed, R3.1). Its LICENSE goes to
# PREFIX/share/fast_lio/LICENSE.
#
# Pinned: FAST_LIO's ROS2 branch and the ikd-Tree commit it records as a submodule.
# One change: C++14 to C++17, because ROS 2 Jazzy's rclcpp needs C++17 (with C++14 the
# RCLCPP_* macros don't compile: std::is_convertible_v). The build fails if FAST_LIO's
# CMakeLists no longer has what the change replaces.
set -euo pipefail
PREFIX="${1:?usage: build.sh PREFIX}"
FAST_LIO_COMMIT=cc3c9e8b1469b33b8072764d6db2348ed6dc597f   # ROS2 branch, 2026-12-07
IKD_TREE_COMMIT=e2e3f4e9d3b95a9e66b1ba83dc98d4a05ed8a3c4   # its include/ikd-Tree submodule
WORK="$(mktemp -d)"
trap 'rm -rf "$WORK"' EXIT

# fetch REPO COMMIT DIR [PATH...]: that commit only, and only the files under PATHs (all
# without): FAST_LIO's tree carries about 130 MB of demo images in doc/, and on a flaky
# connection fetching them failed (R3.1a). Without the file contents first (a partial
# clone), then the sparse paths' files; retried.
retry_git() { local n; for n in 1 2 3 4 5; do "$@" && return 0; sleep $((n * 10)); done; return 1; }
fetch() {
  local repo=$1 commit=$2 dir=$3; shift 3
  git init -q "$dir"
  git -C "$dir" remote add origin "https://github.com/$repo.git"
  retry_git git -C "$dir" fetch -q --depth 1 --filter=blob:none origin "$commit" \
    || { echo "fast_lio: can't fetch $repo $commit" >&2; exit 1; }
  if [ $# -gt 0 ]; then
    git -C "$dir" sparse-checkout set --no-cone "$@"
  fi
  retry_git git -C "$dir" -c advice.detachedHead=false checkout -q FETCH_HEAD \
    || { echo "fast_lio: can't check out $repo $commit" >&2; exit 1; }
  test "$(git -C "$dir" rev-parse HEAD)" = "$commit"
}
fetch hku-mars/FAST_LIO "$FAST_LIO_COMMIT" "$WORK/src/FAST_LIO" \
  /CMakeLists.txt /package.xml /LICENSE /src/ /include/ /msg/ /config/ /launch/ /rviz/
test "$(git -C "$WORK/src/FAST_LIO" ls-tree HEAD include/ikd-Tree | awk '{print $3}')" = "$IKD_TREE_COMMIT"
rmdir "$WORK/src/FAST_LIO/include/ikd-Tree" 2>/dev/null || true
fetch hku-mars/ikd-Tree "$IKD_TREE_COMMIT" "$WORK/src/FAST_LIO/include/ikd-Tree"

cml="$WORK/src/FAST_LIO/CMakeLists.txt"
grep -q 'CMAKE_CXX_STANDARD 14' "$cml" && grep -q 'c++14' "$cml"
sed -i 's/c++14/c++17/g; s/ -std=c++0x//; s/CMAKE_CXX_STANDARD 14/CMAKE_CXX_STANDARD 17/' "$cml"
! grep -qE 'c\+\+14|c\+\+0x' "$cml"

set +u   # ROS's setup scripts read unset variables
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
# shellcheck disable=SC1091
source /opt/livox_msgs/setup.bash
set -u
colcon --log-base "$WORK/log" build --base-paths "$WORK/src" --build-base "$WORK/build" \
  --install-base "$PREFIX" --merge-install --event-handlers console_cohesion- \
  --cmake-args -DCMAKE_BUILD_TYPE=Release >/dev/null
install -Dm644 "$WORK/src/FAST_LIO/LICENSE" "$PREFIX/share/fast_lio/LICENSE"
echo "fast_lio $FAST_LIO_COMMIT (ikd-Tree $IKD_TREE_COMMIT) in $PREFIX (source $PREFIX/setup.bash)"
