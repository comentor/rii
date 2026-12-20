#!/usr/bin/env bash
# The real brains flying real PX4 SITL drones on the box over the bc (Nanaimo) world. Run it on the laptop.
# docs/brain.md ("On the box").
#
#   swarm-box.sh up [--drones 2,3,4] [--no-hubs] [--no-sync]   sync the repo to box:~/rii-brain, build the brain
#                                                             there, start one brain per drone and the two hubs (--no-hubs: drones only)
#   swarm-box.sh down                                         stop every process this script started on the box
#   swarm-box.sh status                                       processes, the last state line of every drone
#   swarm-box.sh take N | release N                           a Zenoh stand-in for a pilot's mode switch (d N)
#   swarm-box.sh ui                                           print the commands for the mission-control UI here
#   swarm-box.sh logs [N]                                     tail a brain's log (default: all)
#
# The PX4 instances (and Gazebo) are NOT started here: sim/box/scripts/up.sh and add_vehicle.sh own them.
# Drone N = PX4 instance N-1, MAV_SYS_ID N, its onboard MAVLink link at UDP 14540+N-1. Drone 1 is a person's
# (QGroundControl + joystick): it is only started when you list it in --drones.
# Zenoh: peers, no broker, over mutual TLS. Brains listen on tls/0.0.0.0:775N (hubs 7741 beach, 7742 hill) and connect
# to each other on 127.0.0.1; the laptop connects to them over the tailnet (`swarm-box.sh ui`). The laptop makes a CA
# (`rii pki`, under out/swarm-box-pki, the CA key never leaves it) and one certificate per brain; `up` ships each brain
# only its own certificate, the key and ca.crt, to out/swarm-box-tls/<name> on the box. A brain may publish only under its
# own keys (the Zenoh access control, docs/security.md); the laptop's `ui`/`take` use the `ui`/`operator` certificates.
# NOT RUN: this script needs a box with PX4 and Gazebo, which the development machine does not have (docs/security.md).
# The 0.0.0.0 bind is on purpose (the laptop dials the box's tailnet address, the box's own peers 127.0.0.1).
# Optional, "with the simulator" path. Env: BOX (required: user@host, no default)  BOX_DIR (rii-brain)  PIXI (~/.pixi/bin/pixi on the box)
#      BOX_IP (the box address that `ui` prints for this laptop to dial; default: the box's `tailscale ip -4`,
#      so the box needs Tailscale unless BOX_IP is set)
set -euo pipefail
BOX_DIR=${BOX_DIR:-rii-brain}
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)

# ── on the box ────────────────────────────────────────────────────────────────────────────────────
if [ "${1:-}" = "--on-box" ]; then
  shift
  cd "$HOME/$BOX_DIR"
  OUT=$PWD/out/swarm-box
  PIXI=${PIXI:-$HOME/.pixi/bin/pixi}
  BIN=$PWD/fleet/target/release/brain
  TLS=$PWD/out/swarm-box-tls   # one directory per brain, put there by the laptop's `up`
  mkdir -p "$OUT"
  cmd=$1; shift
  source "$HERE/scripts/pids.sh"
  stop_all() {
    if [ -f "$OUT/pids" ]; then
      # TERM: a brain lands nothing and flies nothing on its own after this; PX4 then runs its offboard-loss failsafe.
      # Only a pid that is still a brain is signalled (the file may be stale after a reboot); then KILL what is left.
      pids_stop "$OUT/pids" "$PID_RE_BRAIN" 1
      rm -f "$OUT/pids"
    fi
  }
  case "$cmd" in
    build)
      free -m | awk 'NR==2 {print "MemAvailable MB:", $7}'
      "$PIXI" run --frozen cargo build --release -j8 --manifest-path fleet/Cargo.toml -p brain ;;
    up)
      DRONES=$1 HUBS=$2
      [ -x "$BIN" ] || { echo "no brain binary: swarm-box.sh up builds it" >&2; exit 1; }
      stop_all
      rm -rf "$OUT"/d[0-9]* "$OUT"/*.log   # a new run starts with clean state and logs
      ALL=$(echo "$DRONES" | tr ',' ' ')
      EPOCH=$(date +%s)
      # every other process's endpoint, on this machine
      peers() { # peers <own port>
        local own=$1 p out=""
        for p in $PORTS; do [ "$p" = "$own" ] || out="$out${out:+,}tls/127.0.0.1:$p"; done
        echo "$out"
      }
      PORTS=""
      [ "$HUBS" = 1 ] && PORTS="7741 7742"
      for d in $ALL; do PORTS="$PORTS 775$d"; done
      common=(--site patrol/site-bc --epoch "$EPOCH" --time-scale 1)
      if [ "$HUBS" = 1 ]; then
        for h in beach:7741 hill:7742; do
          name=${h%%:*}; port=${h##*:}
          setsid nohup "$BIN" --role hub --hub "$name" "${common[@]}" --tls-dir "$TLS/hub-$name" --listen "tls/0.0.0.0:$port" --connect "$(peers "$port")" \
            > "$OUT/hub-$name.log" 2>&1 < /dev/null &
          echo $! >> "$OUT/pids"
        done
      fi
      for d in $ALL; do
        port=775$d
        BRAIN_PX4_TRACE=1 setsid nohup "$BIN" --role drone --id "$d" --logic v2 --backend px4 "${common[@]}" \
          --bay sim/world/bc/bc.json --work "$OUT/d$d" --fresh \
          --tls-dir "$TLS/d$d" --listen "tls/0.0.0.0:$port" --connect "$(peers "$port")" \
          > "$OUT/d$d.log" 2>&1 < /dev/null &
        echo $! >> "$OUT/pids"
      done
      sleep 3
      echo "started: drones $DRONES$([ "$HUBS" = 1 ] && echo ' + hubs beach, hill'); logs in $OUT/"
      ;;
    down) stop_all; echo "swarm stopped" ;;
    status)
      [ -f "$OUT/pids" ] && while read -r pid; do if pid_is_ours "$pid" "$PID_RE_BRAIN"; then echo "alive $pid $(pid_cmdline "$pid" | cut -c1-120)"; else echo "DEAD  $pid"; fi; done < "$OUT/pids" || echo "nothing started"
      for f in "$OUT"/d*/state.jsonl; do [ -f "$f" ] && echo "$(basename "$(dirname "$f")"): $(tail -n1 "$f")"; done
      free -m | awk 'NR==2 {print "MemAvailable MB:", $7}' ;;
    take|release)
      H=false; [ "$cmd" = take ] && H=true
      "$BIN" --role control --id "$1" --human "$H" --site patrol/site-bc --tls-dir "$TLS/operator" --listen "tls/127.0.0.1:7790" --connect "tls/127.0.0.1:775$1" ;;
    logs)
      if [ -n "${1:-}" ]; then tail -n 40 -F "$OUT/d$1.log"; else tail -n 5 -F "$OUT"/*.log; fi ;;
  esac
  exit 0
fi

# ── on the laptop ────────────────────────────────────────────────────────────────────────────────────
# BOX is checked here, not at the top: the --on-box half runs on the box itself, over ssh, where BOX is not set
usage() { awk 'NR > 1 { if (!/^#/) exit; sub(/^# ?/, ""); print }' "$0"; }   # the head comment, up to the first line that is not one
case "${1:-}" in -h|--help|help) usage; exit 0 ;; esac
BOX=${BOX:?set BOX=user@host (or an ssh alias) of the Linux machine that runs the simulator (no default)}
DRONES=2,3,4 HUBS=1 SYNC=1
cmd=${1:-}; [ $# -gt 0 ] && shift
while [ $# -gt 0 ]; do
  case "$1" in
    --drones) DRONES=$2; shift ;;
    --hubs) HUBS=1 ;;
    --no-hubs) HUBS=0 ;;
    --no-sync) SYNC=0 ;;
    *) ARG=$1 ;;
  esac
  shift
done
on_box() { ssh "$BOX" "BOX_DIR=$BOX_DIR bash \$HOME/$BOX_DIR/scripts/swarm-box.sh --on-box $*"; }
sync_up() {
  ssh "$BOX" "mkdir -p $BOX_DIR/patrol $BOX_DIR/sim/world/bc"
  (cd "$HERE" && rsync -a --exclude target --exclude .pixi fleet pixi.toml pixi.lock fleet.toml scripts payloads "$BOX:$BOX_DIR/" \
    && rsync -a patrol/site-bc patrol/DEFAULT_SITE "$BOX:$BOX_DIR/patrol/" \
    && rsync -a sim/world/bc/bc.json "$BOX:$BOX_DIR/sim/world/bc/")
}
# The address of the box that this laptop dials: BOX_IP, else the box's Tailscale address.
box_ip() {
  local ip=${BOX_IP:-}
  [ -n "$ip" ] || ip=$(ssh "$BOX" "tailscale ip -4 2> /dev/null | head -n1" || true)
  [ -n "$ip" ] || { echo "swarm-box.sh: $BOX has no tailnet address (tailscale ip -4 printed nothing): the box needs Tailscale (WSL2 + Tailscale), or set BOX_IP to an address of it that this laptop can reach" >&2; return 1; }
  echo "$ip"
}

# The CA and the certificates: made here, with the rii CLI; only each brain's own directory goes to the box.
# The CA key stays in out/swarm-box-pki on this laptop. Re-running `up` keeps the CA and re-issues the leaf certificates.
ship_certs() {
  local ca=$HERE/out/swarm-box-pki leaf=$HERE/out/swarm-box-leaf ip names d
  ip=$(box_ip)
  RII=$HERE/fleet/target/release/rii
  [ -x "$RII" ] || (cd "$HERE" && pixi run cargo build --release --manifest-path fleet/Cargo.toml -p rii)
  [ -f "$ca/ca.key" ] || "$RII" pki init "$ca"
  rm -rf "$leaf"; mkdir -p "$leaf"
  names="hub-beach hub-hill operator ui"
  for d in 1 2 3 4; do names="$names d$d"; done
  "$RII" pki issue "$ca" --out "$leaf" --host "$ip" $names
  ssh "$BOX" "rm -rf $BOX_DIR/out/swarm-box-tls && mkdir -p $BOX_DIR/out/swarm-box-tls"
  tar -C "$leaf" -cf - . | ssh "$BOX" "tar -C $BOX_DIR/out/swarm-box-tls -xf - && chmod -R go-rwx $BOX_DIR/out/swarm-box-tls"
}

case "$cmd" in
  up)
    cd "$HERE"
    if [ "$SYNC" = 1 ]; then sync_up; fi
    on_box build
    ship_certs
    on_box up "$DRONES" "$HUBS" ;;
  down) on_box down ;;
  status) on_box status ;;
  take|release) on_box "$cmd" "${ARG:?which drone}" ;;
  logs) on_box logs "${ARG:-}" ;;
  ui)
    IP=$(box_ip)
    EP=""; for p in 7751 7752 7753 7754 7741 7742; do EP="$EP --zenoh-connect tls/$IP:$p"; done
    cat <<EOF
On the laptop (repo root; builds the rii CLI, which the page's terminal runs, and rii-ui with the zenoh feature; the UI reads the bc site from RII_SITE):
  pixi run cargo build --release --manifest-path fleet/Cargo.toml -p rii -p rii-ui --features rii-ui/zenoh
  export RII_TLS=$HERE/out/swarm-box-leaf/ui   # the read-only certificate (name "ui")
  RII_SITE=patrol/site-bc fleet/target/release/rii-ui --root . --zenoh --no-fleet --open$EP
  (or: RII_SITE=patrol/site-bc pixi run ui --zenoh --no-open -- $EP --no-fleet)
Listening only (no UI):
  fleet/target/release/brain --role watch --site patrol/site-bc --tls-dir $HERE/out/swarm-box-leaf/ui --connect tls/$IP:7752,tls/$IP:7753,tls/$IP:7754
EOF
    ;;
  *) usage; exit 2 ;;
esac
