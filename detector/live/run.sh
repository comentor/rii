#!/bin/bash
# run.sh - the live perception node on the Linux machine (docs/detector.md, "Live"). Runs on the box, from anywhere:
#   ~/robolab-detector/live/run.sh start [--save FILE.rrd] [--telemetry]   start the node (Rerun :9877, Zenoh :7751) in a 3 GB scope
#   ~/robolab-detector/live/run.sh stop                                    SIGINT: flushes the .rrd, then exits
#   ~/robolab-detector/live/run.sh status                                  node, model, light, boats, memory, VRAM
#   ~/robolab-detector/live/run.sh model none|good|blind                  swap the model the node uses (symlink models/current.toml); none = frames only, no inference
#   ~/robolab-detector/live/run.sh light day|evening                       the scene lighting (light.py)
#   ~/robolab-detector/live/run.sh boats add|remove                        the live boats (boats_add.py / boats_remove.py)
# It never touches the Gazebo world, PX4, drones, docker or other services. A start is refused below 6 GB MemAvailable.
set -u
LIVE=$(cd "$(dirname "$0")" && pwd)
DET_HOME=$(dirname "$LIVE")
PY=$DET_HOME/.pixi/envs/default/bin/python
PID=$LIVE/perceive.pid
LOG=$LIVE/perceive.log
avail() { free -m | awk '/^Mem:/{print $7}'; }
alive() { [ -f "$PID" ] && kill -0 "$(cat "$PID")" 2>/dev/null; }
case "${1:-status}" in
  start)
    shift
    alive && { echo "already running, pid $(cat "$PID")"; exit 0; }
    a=$(avail); [ "$a" -ge 6000 ] || { echo "MemAvailable $a MB < 6000: not starting" >&2; exit 3; }
    [ -e "$LIVE/models/current.toml" ] || [ -L "$LIVE/models/current.toml" ] || ln -sfn boat-good.toml "$LIVE/models/current.toml"
    cd "$DET_HOME"
    nohup systemd-run --user --scope -q -p MemoryMax=3G -p MemorySwapMax=0 "$PY" "$LIVE/perceive.py" "$@" > "$LOG" 2>&1 < /dev/null &
    echo $! > "$PID.sh"
    for _ in $(seq 1 120); do grep -q "perceive: running" "$LOG" 2>/dev/null && break; grep -q "Traceback\|Error" "$LOG" 2>/dev/null && break; sleep 1; done
    pgrep -f "$LIVE/perceive.py" | head -1 > "$PID"
    tail -5 "$LOG"
    ;;
  stop)
    alive || { echo "not running"; rm -f "$PID"; exit 0; }
    kill -INT "$(cat "$PID")"
    for _ in $(seq 1 30); do alive || break; sleep 1; done
    alive && kill -TERM "$(cat "$PID")"
    rm -f "$PID" "$PID.sh"; tail -3 "$LOG"
    ;;
  status)
    alive && echo "node: running, pid $(cat "$PID")" || echo "node: not running"
    echo "model: $(readlink "$LIVE/models/current.toml")  light: $(cat "$LIVE/light.txt" 2>/dev/null || echo day)"
    free -m | awk '/^Mem:/{print "MemAvailable MB:", $7}'
    nvidia-smi --query-gpu=memory.used,memory.total --format=csv,noheader
    tail -3 "$LOG" 2>/dev/null
    ;;
  model)
    case "${2:-}" in
      none) t=none.toml ;; good) t=boat-good.toml ;; blind|evening-blind) t=boat-evening-blind.toml ;;
      *) echo "usage: $0 model none|good|blind" >&2; exit 2 ;;
    esac
    ln -sfn "$t" "$LIVE/models/current.toml" && echo "model -> $t (the node swaps within ~1 s)"
    ;;
  light) /usr/bin/python3 "$LIVE/light.py" "${2:-status}" ;;
  boats)
    case "${2:-}" in
      add) /usr/bin/python3 "$LIVE/boats_add.py" ;; remove) /usr/bin/python3 "$LIVE/boats_remove.py" ;;
      *) echo "usage: $0 boats add|remove" >&2; exit 2 ;;
    esac ;;
  *) echo "usage: $0 start|stop|status|model|light|boats" >&2; exit 2 ;;
esac
