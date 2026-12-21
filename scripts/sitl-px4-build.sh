#!/usr/bin/env bash
# Builds PX4 (the release tag in sim/sih/PX4_TAG) for software-in-the-loop into out/px4-src/build/px4_sitl_nolockstep (PX4's own target without
# the lockstep scheduler: with it, three instances on a loaded machine lost their baro, compass and battery data at the first arm).
# Run it inside the px4 pixi environment (`pixi run -e px4 sitl-build`): that environment holds the compiler, cmake,
# ninja, ccache and the Python packages PX4's build scripts import. Needs git and the network for the first run (a
# shallow clone of PX4 and of the dozen submodules a SITL build reads); a second run builds nothing.
# The result is what the flights use, copied to out/px4 (PX4_INSTALL): bin/px4 and etc/ (PX4's startup scripts and parameters).
# Env: PX4_SRC (out/px4-src)  PX4_INSTALL (out/px4)  CCACHE_DIR (out/ccache)  PX4_JOBS (all cores)
set -euo pipefail
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
TAG=$(tr -d ' \n' < "$HERE/sim/sih/PX4_TAG")
SRC=${PX4_SRC:-$HERE/out/px4-src}
export CCACHE_DIR=${CCACHE_DIR:-$HERE/out/ccache}
export CCACHE_BASEDIR=$SRC CCACHE_COMPRESS=1 CCACHE_MAXSIZE=2G
t0=$(date +%s)
# the submodules that px4_sitl_default reads (the Gazebo, jMAVSim, NuttX and board-specific ones are not needed for SIH)
SUBMODULES="src/modules/mavlink/mavlink src/drivers/gps/devices src/lib/events/libevents
  src/modules/uxrce_dds_client/Micro-XRCE-DDS-Client src/lib/cdrstream/cyclonedds src/lib/cdrstream/rosidl
  src/drivers/uavcan/libdronecan/dsdl src/drivers/uavcan/libdronecan/libuavcan src/lib/heatshrink/heatshrink
  src/lib/crypto/monocypher src/lib/crypto/libtomcrypt src/lib/crypto/libtommath src/drivers/cyphal/libcanard
  src/drivers/cyphal/public_regulated_data_types src/drivers/cyphal/legacy_data_types src/modules/zenoh/zenoh-pico"
if [ ! -d "$SRC/.git" ]; then
  git clone --quiet --depth 1 --branch "$TAG" https://github.com/PX4/PX4-Autopilot.git "$SRC"
fi
[ "$(git -C "$SRC" describe --tags --exact-match 2> /dev/null)" = "$TAG" ] || { echo "sitl-px4-build: $SRC is not at $TAG" >&2; exit 1; }
# shellcheck disable=SC2086
git -C "$SRC" submodule update --init --depth 1 --jobs 8 --quiet $SUBMODULES
t1=$(date +%s)
JOBS=${PX4_JOBS:-$(getconf _NPROCESSORS_ONLN)}
# CI=true: PX4's submodule check then updates quietly instead of asking a question on a terminal
# CMAKE_IGNORE_PREFIX_PATH: a laptop's Homebrew may hold Gazebo's protobuf; PX4 would then try to build its Gazebo messages
# with the environment's compiler and fail. SIH needs none of it, so those prefixes are not looked at.
cd "$SRC"
# a static libstdc++ keeps the cached binary independent of the compiler environment that built it
[ "$(uname -s)" = Linux ] && export LDFLAGS="${LDFLAGS:-} -static-libstdc++ -static-libgcc"
CI=true make px4_sitl_nolockstep -j"$JOBS" CMAKE_ARGS="-DCMAKE_C_COMPILER_LAUNCHER=ccache -DCMAKE_CXX_COMPILER_LAUNCHER=ccache -DCMAKE_IGNORE_PREFIX_PATH=/opt/homebrew"
B=$SRC/build/px4_sitl_nolockstep
[ -x "$B/bin/px4" ] && [ -d "$B/etc/init.d-posix" ] || { echo "sitl-px4-build: no px4 binary in $B" >&2; exit 1; }
# what a flight needs, and nothing else: the binary and PX4's startup scripts and parameters (the nightly job caches this folder)
INSTALL=${PX4_INSTALL:-$HERE/out/px4}
rm -rf "$INSTALL"; mkdir -p "$INSTALL"
cp -R "$B/bin" "$B/etc" "$INSTALL/"
t2=$(date +%s)
echo "sitl-px4-build: PX4 $TAG, fetch $((t1 - t0)) s, build $((t2 - t1)) s, ccache: $(ccache -s 2> /dev/null | grep -i 'hit rate' | head -1 | tr -s ' ')"
echo "sitl-px4-build: $INSTALL/bin/px4"
