#!/usr/bin/env bash
# libs.sh - on the box: make <detector dir>/live-libs, the Python packages perceive.py needs that the pixi env of
# detector/box does not carry (they are not in its lock): rerun-sdk (the viewer stream), eclipse-zenoh (rii/event/d1) and
# pyarrow. perceive.py appends that folder to sys.path after the env's own packages. install.sh runs this over ssh.
#
#   detector/live/libs.sh [DIR]     DIR = the detector dir (default $ROBOLAB_DETECTOR_DIR or robolab-detector, under $HOME)
#
# Idempotent: nothing happens when the folder already holds the packages (delete it to get newer ones). The box's own
# python3 and pip do the work with `pip install --target`, which puts files into that folder only and never into the system
# (the "externally managed" mark of the distribution guards the system site-packages, not a --target folder). Needs the
# internet on the box, python3.12 (the version of the pixi env) and about 1 GB (numpy, Pillow and the rest that Rerun pulls
# in come along; the env's own copies stay first on the path). The versions follow the repo: Rerun 0.42 as the root
# pixi.toml pins it, Zenoh 1.10 like the fleet's crates.
set -euo pipefail
DET=${1:-${ROBOLAB_DETECTOR_DIR:-robolab-detector}}
case "$DET" in /*) ;; *) DET=$HOME/$DET ;; esac
LIBS=$DET/live-libs
need() { PYTHONPATH=$1 python3 -c "import rerun, zenoh, pyarrow" > /dev/null 2>&1; }
if [ -d "$LIBS" ] && need "$LIBS"; then echo "live-libs: present in $LIBS"; exit 0; fi
command -v python3 > /dev/null || { echo "libs.sh: no python3 on this machine" >&2; exit 1; }
python3 -c 'import sys; sys.exit(sys.version_info[:2] != (3, 12))' \
  || { echo "libs.sh: python3 here is $(python3 -V 2>&1), the pixi env is 3.12: install python3.12 (apt) and run this again" >&2; exit 1; }
python3 -m pip --version > /dev/null 2>&1 || { echo "libs.sh: python3 has no pip: sudo apt install python3-pip" >&2; exit 1; }
mkdir -p "$DET"
TMP=$(mktemp -d "$DET/.live-libs.XXXXXX")
trap 'rm -rf "$TMP"' EXIT
echo "live-libs: installing rerun-sdk 0.42, eclipse-zenoh 1.10, pyarrow into $LIBS ..."
python3 -m pip install --quiet --disable-pip-version-check --only-binary :all: --target "$TMP" \
  'rerun-sdk==0.42.*' 'eclipse-zenoh==1.10.*' pyarrow
need "$TMP" || { echo "libs.sh: the packages were installed but do not import with python3 (see above)" >&2; exit 1; }
rm -rf "$LIBS"
mv "$TMP" "$LIBS"
echo "live-libs: ready in $LIBS"
