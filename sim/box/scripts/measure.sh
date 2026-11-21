#!/bin/bash
# measure.sh - sample RAM (RSS per component + system), VRAM and Gazebo RTF once per second.
# Usage: scripts/measure.sh <seconds> [world=default] > out.csv
#   rss_flight_py = offboard_hop.py / bay_flight.py ; rss_rerun_py = rerun_bay.py ; rss_bridge = ros_gz parameter_bridge
#   mem_avail_mb  = MemAvailable of the whole WSL VM (includes Docker Desktop's containers, which are not ours)
# Shared box: only OUR processes are counted (scripts/simenv.sh), and RTF is read from our gz partition.
. "$(dirname "$0")/simenv.sh"
DUR=${1:-60}
WORLD=${2:-default}
echo "t,rss_gz_mb,rss_px4_mb,rss_agent_mb,rss_flight_py_mb,rss_rerun_py_mb,rss_bridge_mb,sys_used_mb,mem_avail_mb,swap_used_mb,vram_used_mb,gpu_util,rtf"
rss() { # sum RSS (MB) of OUR processes whose cmdline matches $1
  local pids; pids=$(sim_pgrep -f "$1" | tr '\n' ' ')
  [ -z "$pids" ] && { echo 0; return; }
  ps -o rss= -p $pids 2>/dev/null | awk '{s+=$1} END {printf "%.0f", s/1024}'
}
for i in $(seq 1 "$DUR"); do
  rtf=$(timeout 2 gz topic -e -t "/world/$WORLD/stats" -n 1 2>/dev/null | awk '/^real_time_factor/ {print $2}')
  read -r used avail swap < <(free -m | awk '/^Mem:/ {u=$3; a=$7} /^Swap:/ {s=$3} END {print u, a, s}')
  read -r vram util < <(nvidia-smi --query-gpu=memory.used,utilization.gpu --format=csv,noheader,nounits | tr -d ' ' | tr ',' ' ')
  echo "$i,$(rss '^gz sim'),$(rss '^/home/[^ ]*/bin/px4 '),$(rss MicroXRCEAgent),$(rss '(^|/)python[0-9.]* [^ ]*(offboard_hop|bay_flight)\.py'),$(rss '(^|/)python[0-9.]* [^ ]*rerun_bay\.py'),$(rss 'parameter_bridge'),$used,$avail,$swap,$vram,$util,${rtf:-NA}"
  sleep 0.5
done
