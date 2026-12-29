#!/usr/bin/env bash
# Build OpenVINS (roadmap R3.5, agreed) into PREFIX, for stereo VIO on the simulated
# OAK-D Lite:
#   docker/open_vins/build.sh /opt/open_vins      # the dev image (Dockerfile)
# then: source PREFIX/setup.bash (the entry point does). Needs libceres-dev (ov_init).
#
# OpenVINS is GPL-3.0 (rpng/open_vins, LICENSE). GDN's code isn't. So, as FAST-LIO2
# (docker/fast_lio/build.sh), it is built here in the image, not in gdn_workspace, runs as
# its own ROS node (ov_msckf's run_subscribe_msckf), and GDN only ever reads the
# nav_msgs/Odometry it publishes. No GDN code links to it or includes its headers. Its
# LICENSE goes to PREFIX/share/ov_msckf/LICENSE.
#
# Pinned: OpenVINS master. Only ov_core, ov_init and ov_msckf are built (ov_eval and
# ov_data aren't needed: TEST-060 scores against the simulation's truth itself).
set -euo pipefail
PREFIX="${1:?usage: build.sh PREFIX}"
OPEN_VINS_COMMIT=69488123ed9362dd44b6f28e7f4680abbff1442b   # master, 2025-11-30
WORK="$(mktemp -d)"
trap 'rm -rf "$WORK"' EXIT

# That commit only, and only the packages built plus config/ (ov_msckf installs it; docs/
# and ov_data/ are large), as docker/fast_lio/build.sh does; retried, since long GitHub
# transfers get cut.
retry_git() { local n; for n in 1 2 3 4 5; do "$@" && return 0; sleep $((n * 10)); done; return 1; }
dir="$WORK/src/open_vins"
git init -q "$dir"
git -C "$dir" remote add origin https://github.com/rpng/open_vins.git
retry_git git -C "$dir" fetch -q --depth 1 --filter=blob:none origin "$OPEN_VINS_COMMIT" \
  || { echo "open_vins: can't fetch $OPEN_VINS_COMMIT" >&2; exit 1; }
git -C "$dir" sparse-checkout set --no-cone /LICENSE /config/ /ov_core/ /ov_init/ /ov_msckf/
retry_git git -C "$dir" -c advice.detachedHead=false checkout -q FETCH_HEAD \
  || { echo "open_vins: can't check out $OPEN_VINS_COMMIT" >&2; exit 1; }
test "$(git -C "$dir" rev-parse HEAD)" = "$OPEN_VINS_COMMIT"

# Two changes for ROS 2 Jazzy, which the build fails without (TEST-060), each checked so a
# new pin that no longer has what they replace stops the build:
#  - Jazzy dropped the .h headers of image_transport, tf2_geometry_msgs and cv_bridge;
#    the same headers are .hpp.
#  - C++14 to C++17: Jazzy's rclcpp needs C++17 (as docker/fast_lio/build.sh).
hdrs='image_transport/image_transport|tf2_geometry_msgs/tf2_geometry_msgs|cv_bridge/cv_bridge'
mapfile -t files < <(grep -rlE "#include <($hdrs)\.h>" "$dir"/ov_core/src "$dir"/ov_init/src "$dir"/ov_msckf/src)
test "${#files[@]}" -ge 3
sed -i -E "s#(\#include <($hdrs))\.h>#\1.hpp>#" "${files[@]}"
if grep -rqE "#include <($hdrs)\.h>" "$dir"/ov_core/src "$dir"/ov_init/src "$dir"/ov_msckf/src; then
  echo "open_vins: .h includes left after the Jazzy patch" >&2; exit 1
fi
for p in ov_core ov_init ov_msckf; do
  grep -q 'set(CMAKE_CXX_STANDARD 14)' "$dir/$p/CMakeLists.txt"
  sed -i 's/set(CMAKE_CXX_STANDARD 14)/set(CMAKE_CXX_STANDARD 17)/' "$dir/$p/CMakeLists.txt"
done

set +u   # ROS's setup scripts read unset variables
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
set -u
# Capped: one package at a time, 4 compilers. Uncapped (16 at once, each 1 GB or more on
# OpenVINS's Eigen-heavy files) it ran a 15 GB laptop out of memory and brought it down
# (26 Dec 2026). GDN_BUILD_JOBS changes the cap.
export MAKEFLAGS="-j${GDN_BUILD_JOBS:-4}"
colcon --log-base "$WORK/log" build --base-paths "$WORK/src" --build-base "$WORK/build" \
  --install-base "$PREFIX" --merge-install --event-handlers console_cohesion- \
  --executor sequential --packages-select ov_core ov_init ov_msckf \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DENABLE_ROS=ON
install -Dm644 "$dir/LICENSE" "$PREFIX/share/ov_msckf/LICENSE"
echo "open_vins $OPEN_VINS_COMMIT in $PREFIX (source $PREFIX/setup.bash)"
