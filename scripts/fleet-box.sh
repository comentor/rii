#!/usr/bin/env bash
# The rii fleet ON THE BOX: two hub agents and the agents of drones 2, 3, 4, whose payload is the real brain
# (payloads/brain-px4*, fleet/brain, px4 backend) flying the real PX4 SITL instance. Run it on the laptop.
# docs/rii.md ("On the box"), docs/brain.md ("On the box").
#
#   fleet-box.sh stage            sync the repo to box:~/rii-fleet/src, build brain + rii-agent THERE (linux-64),
#                                 fetch the brain binary into payloads/brain-px4-common/bin (what a release carries)
#   fleet-box.sh up [--fly]       make the CA and the certificates here (out/box-fleet/ca, the CA key stays on this laptop), ship each device only its own
#                                 to box:~/rii-fleet/tls/<name>, start the two Zenoh hubs of the brain and the five agents over mutual TLS;
#                                 the drones STAND DOWN (stay on their pads) until `resume`; --fly: the last release flies at once
#   fleet-box.sh status           processes, per drone: release, docked, last state line
#   fleet-box.sh home [--no-wait]  call every drone home: it leaves its sector, lands on its pad and STAYS there (no
#                                 relaunch after the charge) until `resume`; waits until all are down (8 min at most)
#   fleet-box.sh resume           clear the stand-down: the drones charge and fly again
#   fleet-box.sh drone1 up|down    drone 1 as a fourth swarm member: start / stop ITS brain (handed to the person at start)
#   fleet-box.sh release 1         the brain flies drone 1 (own pad slot, sector by auction)
#   fleet-box.sh take 1            the person has drone 1 at once (the brain stops commanding; PX4 goes to Position mode)
#   fleet-box.sh down [--now]     `home`, then stop the agents once every drone sits on its pad (a brain is never killed
#                                 in the air); --now stops at once (a drone in the air then falls back on PX4's offboard-loss failsafe)
#   fleet-box.sh env              fetch the box's fleet.toml (with the devices' public keys) to out/box-fleet/ and print what the laptop CLI and the UI need
#   fleet-box.sh ui [run]         build mission control of the box (rii-ui with zenoh) and print its command; `ui run` starts it
#                                 (RII_TLS = the `ui` certificate for the page's own fleet links; page on http://127.0.0.1:${RII_UI_PORT:-7810}, the box's own buttons)
#
# NOT started here: Gazebo and PX4 (sim/box/scripts/up.sh owns them). Drone 1 (PX4 instance 0) is a person's: no agent,
# no brain, never touched. Drone N = PX4 instance N-1, UDP 14540+N-1, Zenoh tls/0.0.0.0:775N (hubs 7741 beach, 7742 hill).
# That bind is on purpose (the laptop dials the box's tailnet address, the box's own peers 127.0.0.1). Agent HTTP and
# Zenoh are both mutual TLS with one certificate per device (docs/security.md); there is no shared token any more.
# NOT RUN: this script needs a Linux box with Gazebo and PX4, which the development machine does not have. Its TLS part
# is written to the same commands that scripts/local-fleet.sh runs (and the tests cover), but it has not been executed.
# Agents: hub-beach 7701, hub-hill 7702, d2..d4 7712..7714, all on the box's tailnet address.
# Optional, "with the simulator" path (a Linux machine running Gazebo + PX4 over ssh).
# Env: BOX (required: ssh host or alias)  F_DIR (rii-fleet)  BOX_IP (the box address the agents bind and the laptop dials;
#      default: the box's `tailscale ip -4`, so the box needs Tailscale (WSL2 + Tailscale) unless BOX_IP is set)
set -euo pipefail
F_DIR=${F_DIR:-rii-fleet}
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)

# ── on the box ────────────────────────────────────────────────────────────────────────────────────
if [ "${1:-}" = "--on-box" ]; then
  shift
  F=$HOME/$F_DIR
  SRC=$F/src
  ST=$F/state
  PIXI=${PIXI:-$HOME/.pixi/bin/pixi}
  cd "$SRC"
  source "$HERE/scripts/pids.sh"
  PID_RE_ANY='(^|/)(brain|rii-agent)( |$)'   # every process of the pids file is one of these two
  cmd=$1; shift
  # IP = the address the agents bind and the laptop dials: BOX_IP (the laptop passes its own on), else this machine's Tailscale
  # one. Only `up` and `ip` need it, so status, down, home ... also work on a box without Tailscale.
  IP=${BOX_IP:-$(tailscale ip -4 2> /dev/null | head -n1 || true)}
  need_ip() { [ -n "$IP" ] || { echo "no tailnet address on this machine (tailscale ip -4 printed nothing): run Tailscale here, or set BOX_IP to an address of this machine that the laptop can reach" >&2; exit 1; }; }
  agent_port() { case "$1" in hub-beach) echo 7701 ;; hub-hill) echo 7702 ;; d[234]) echo "771${1#d}" ;; esac; }
  # d2 d3 d4, plus d1 while its brain runs and the brain (not a person) flies it
  swarm() {
    echo "d2 d3 d4"
    d1_alive && [ ! -f "$ST/d1/work/human" ] && echo "d1"
    true
  }
  d1_alive() { [ -f "$ST/pids" ] && while read -r name pid; do [ "$name" = d1 ] && pid_is_ours "$pid" "$PID_RE_ANY" && return 0; done < "$ST/pids"; return 1; }
  # every drone on its pad and charging (the brain's own state line), not merely "armed on the pad"
  down_count() { # prints how many of d2 d3 d4 are NOT down
    local air=0 d
    for d in $(swarm); do
      w=$ST/$d/work
      [ "$(cat "$w/docked" 2>/dev/null)" = 1 ] && tail -n1 "$w/state.jsonl" 2>/dev/null | grep -q '"phase":"charging"' || air=$((air + 1))
    done
    echo "$air"
  }
  wait_down() { # wait_down <max seconds>; returns 0 when all are down
    local t=0 air
    while :; do
      air=$(down_count)
      [ "$air" = 0 ] && { echo "all drones are down on their pads (${t}s)"; return 0; }
      [ "$t" -ge "$1" ] && return 1
      [ $((t % 20)) = 0 ] && echo "waiting for $air drone(s) to land ... (${t}s)"
      sleep 5; t=$((t + 5))
    done
  }
  alive() { [ -f "$ST/pids" ] && while read -r name pid; do pid_is_ours "$pid" "$PID_RE_ANY" && echo "$name $pid"; done < "$ST/pids"; true; }
  case "$cmd" in
    build)
      free -m | awk 'NR==2 {print "MemAvailable MB:", $7}'
      "$PIXI" run --frozen cargo build --release -j8 --manifest-path fleet/Cargo.toml -p brain -p rii-agent ;;
    up)
      need_ip
      read -r OPKEY || true   # the operator's PUBLIC key: the agents obey what it signed, nothing else
      [ -n "$OPKEY" ] || { echo "the operator's public key must come on stdin (fleet-box.sh up sends it)" >&2; exit 1; }
      TLS=$F/tls   # one directory per device (ca.crt, <name>.crt, <name>.key), put there by the laptop's `up`
      for n in hub-beach hub-hill d1 d2 d3 d4; do [ -f "$TLS/$n/$n.key" ] || { echo "no certificate for $n in $TLS (fleet-box.sh up ships them)" >&2; exit 1; }; done
      FRESH=; HOLD=1
      for a in "$@"; do case "$a" in --fresh) FRESH=--fresh ;; --fly) HOLD= ;; *) echo "up [--fresh] [--fly]" >&2; exit 2 ;; esac; done
      [ -z "$(alive)" ] || { echo "already running (fleet-box.sh status); down first" >&2; exit 1; }
      [ -x fleet/target/release/brain ] && [ -x fleet/target/release/rii-agent ] || { echo "nothing built: fleet-box.sh stage" >&2; exit 1; }
      avail=$(free -m | awk 'NR==2 {print $7}')
      [ "$avail" -ge 5000 ] || { echo "MemAvailable $avail MB < 5000: not starting" >&2; exit 1; }
      # PX4 instances 1,2,3 (drones 2,3,4) must stand; this script never starts or restarts them
      for i in 1 2 3; do pgrep -f "px4 -i $i -d" > /dev/null || { echo "PX4 instance $i is not running; bring-up is sim/box/scripts/up.sh, not this script" >&2; exit 1; }; done
      # a px4-backend brain of another script would fight ours for the MAVLink ports; any process on our ports likewise
      if pgrep -f "release/brain .*--backend px4" > /dev/null; then echo "another px4 brain is running (swarm-box.sh down first)" >&2; exit 1; fi
      for p in 7701 7702 7712 7713 7714 7741 7742 7752 7753 7754; do ss -ltn | grep -q ":$p " && { echo "port $p is in use" >&2; exit 1; }; done
      [ "$FRESH" = --fresh ] && rm -rf "$ST"
      mkdir -p "$ST"
      printf '%s\n' "$OPKEY" > "$ST/operator.pub"
      # A show starts on purpose: `up` leaves the drones standing down (the brains read the file at start and stay on
      # their pads); `resume` starts the patrol. --fly: no hold, the agents' last release flies at once.
      if [ -n "$HOLD" ]; then
        for d in d2 d3 d4; do mkdir -p "$ST/$d/work"; : > "$ST/$d/work/standby"; done
      fi
      export RII_SITE=$SRC/patrol/site-bc RII_PIXI=$PIXI
      BIN=$SRC/fleet/target/release
      EPOCH=$(date +%s)
      : > "$ST/pids"
      for h in beach:7741 hill:7742; do
        name=${h%%:*}; port=${h##*:}
        setsid nohup "$BIN/brain" --role hub --hub "$name" --site patrol/site-bc --epoch "$EPOCH" --time-scale 1 \
          --tls-dir "$TLS/hub-$name" --listen "tls/0.0.0.0:$port" --connect tls/127.0.0.1:7752,tls/127.0.0.1:7753,tls/127.0.0.1:7754 > "$ST/zhub-$name.log" 2>&1 < /dev/null &
        echo "zhub-$name $!" >> "$ST/pids"
      done
      # The registry the agents read: the fleet's name and every device's public key (made here, under its root, when it has none).
      {
        printf 'fleet = "box"\ntls_dir_env = "RII_TLS"\npresence_window_seconds = 30\n'
        for entry in "hub-beach hub 0" "hub-hill hub 0" "d2 drone 2" "d3 drone 3" "d4 drone 4"; do
          set -- $entry
          printf '\n[[device]]\nname = "%s"\nkind = "%s"\n' "$1" "$2"
          if [ "$2" = drone ]; then printf 'index = %d\n' "$3"; fi
          printf 'url = "https://%s:%s"\npubkey = "%s"\n' "$IP" "$(agent_port "$1")" "$("$BIN/rii-agent" identity "$ST/$1")"
        done
      } > "$ST/fleet.toml"
      export RII_OPERATOR_KEYS="$ST/operator.pub" RII_FLEET="$ST/fleet.toml"
      HUBS="--hub hub-beach=https://$IP:7701 --hub hub-hill=https://$IP:7702"
      HUBS_R="--hub hub-hill=https://$IP:7702 --hub hub-beach=https://$IP:7701"
      start() { # name kind index [hub args…]
        local name=$1 kind=$2 index=$3; shift 3
        RII_TLS_DIR="$TLS/$name" setsid nohup "$BIN/rii-agent" --name "$name" --kind "$kind" --index "$index" --listen "$IP:$(agent_port "$name")" --root "$ST/$name" "$@" \
          > "$ST/$name.log" 2>&1 < /dev/null &
        echo "$name $!" >> "$ST/pids"
      }
      start hub-beach hub 0
      start hub-hill hub 0
      # d2, d3 fetch from hub-beach first, d4 from hub-hill first
      start d2 drone 2 $HUBS
      start d3 drone 3 $HUBS
      start d4 drone 4 $HUBS_R
      sleep 2
      echo "started on $IP: $(alive | wc -l) processes (zenoh hubs beach hill; agents hub-beach hub-hill d2 d3 d4); state in $ST$([ -n "$HOLD" ] && echo '; STANDING DOWN: fleet-box.sh resume starts the patrol')" ;;
    fleet) cat "$ST/fleet.toml" ;;
    home|resume)
      # Stand-down = a file `standby` in each drone's work folder: the brain polls it every second, calls the drone
      # home, and keeps it on its pad for as long as the file exists (it survives a restart of the brain / a release switch).
      if [ "$cmd" = resume ]; then
        for d in d1 d2 d3 d4; do rm -f "$ST/$d/work/standby"; done
        echo "stand-down cleared: the drones charge and fly again"
      else
        for d in $(swarm); do mkdir -p "$ST/$d/work"; : > "$ST/$d/work/standby"; done
        echo "called home: $(swarm | tr '\n' ' ')"
        [ "${1:-}" = --no-wait ] || wait_down 480 || { echo "not every drone is down after 8 min: fleet-box.sh status" >&2; exit 3; }  # non-zero: the caller (mission control) must not go on to switch drones that are still flying
      fi ;;
    down)
      NOW=${1:-}
      if [ "$NOW" != --now ]; then
        for d in $(swarm); do mkdir -p "$ST/$d/work"; : > "$ST/$d/work/standby"; done
        wait_down 480 || echo "still airborne after 8 min: stopping anyway" >&2
      fi
      # only a pid that is still a brain or an agent is signalled (the file may be stale after a reboot): TERM, 3 s, KILL
      pids_stop "$ST/pids" "$PID_RE_ANY" 3
      rm -f "$ST/pids"
      # a fresh `up` flies; the flag was only for this run
      for d in d1 d2 d3 d4; do rm -f "$ST/$d/work/standby"; done
      echo "fleet stopped" ;;
    status)
      if [ -z "$(alive)" ]; then echo "nothing running"; else
        [ -f "$ST/pids" ] && while read -r name pid; do if pid_is_ours "$pid" "$PID_RE_ANY"; then echo "alive $name $pid"; else echo "DEAD  $name $pid"; fi; done < "$ST/pids"
      fi
      for d in d2 d3 d4; do
        w=$ST/$d/work
        rel=$(tail -n1 "$ST/$d/history.json" 2>/dev/null | tr -d ' \n' | sed 's/.*"\([0-9a-f]\{16\}\)".*/\1/' || true)   # no history yet (tail fails): not a reason to stop the status
        echo "$d release=${rel:-none} docked=$(cat "$w/docked" 2>/dev/null || echo -)$([ -f "$w/standby" ] && echo ' STANDBY') $(tail -n1 "$w/state.jsonl" 2>/dev/null | cut -c1-150)"
      done
      if d1_alive; then echo "d1 brain runs: $([ -f "$ST/d1/work/human" ] && echo 'PERSON flies' || echo 'BRAIN flies')$([ -f "$ST/d1/work/standby" ] && echo ' STANDBY') $(tail -n1 "$ST/d1/work/state.jsonl" 2>/dev/null | cut -c1-120)"; fi
      pgrep -af "release/brain --role" | cut -c1-100 || true   # pgrep exits 1 when no brain runs: that must not skip the line below
      free -m | awk 'NR==2 {print "MemAvailable MB:", $7}' ;;
    d1)
      # Drone 1 (PX4 instance 0, the camera, flown by a person through QGroundControl) as a fourth swarm member.
      #   d1 up       start ITS brain, handed to the person from the first tick: it listens, gossips "human" (the
      #               neighbours cover its sector) and sends PX4 nothing. No agent: it is not rolled out by rii.
      #   d1 release  the brain flies it (own pad slot, sector by auction). On a pad: it charges to the profile's
      #               level and takes off; in the air: it takes OFFBOARD and bids for a sector.
      #   d1 take     the person has it at once: the brain stops commanding, PX4 is put into Position mode.
      #   d1 down     stop the brain (take first if it flies)
      sub=${1:-}
      case "$sub" in
        up)
          d1_alive && { echo "drone 1's brain already runs" >&2; exit 1; }
          [ -x fleet/target/release/brain ] || { echo "nothing built: fleet-box.sh stage" >&2; exit 1; }
          [ -f "$ST/pids" ] || { echo "the fleet is not up (fleet-box.sh up first)" >&2; exit 1; }
          for p in 7751 14540; do ss -lntu | grep -q ":$p " && { echo "port $p is in use (another brain on drone 1?)" >&2; exit 1; }; done
          avail=$(free -m | awk 'NR==2 {print $7}')
          [ "$avail" -ge 5000 ] || { echo "MemAvailable $avail MB < 5000: not starting" >&2; exit 1; }
          cur=$(tail -n1 "$ST/d2/history.json" 2>/dev/null | tr -d ' \n' | sed 's/.*"\([0-9a-f]\{16\}\)".*/\1/')
          [ -f "$ST/d2/releases/$cur/brain.toml" ] || { echo "cannot find d2's current release (status)" >&2; exit 1; }
          rm -rf "$ST/d1"; mkdir -p "$ST/d1/work"
          cp "$ST/d2/releases/$cur/brain.toml" "$ST/d1/brain.toml"   # drone 1 flies the profile drone 2 flies now
          : > "$ST/d1/work/human"
          export RII_SITE=$SRC/patrol/site-bc
          cd "$ST/d1"
          setsid nohup "$SRC/fleet/target/release/brain" --role drone --id 1 --backend px4 --bay "$SRC/sim/world/bc/bc.json" --time-scale 1 \
            --work "$ST/d1/work" --tls-dir "$F/tls/d1" --listen tls/0.0.0.0:7751 --connect tls/127.0.0.1:7741,tls/127.0.0.1:7742,tls/127.0.0.1:7752,tls/127.0.0.1:7753,tls/127.0.0.1:7754 \
            > "$ST/d1.log" 2>&1 < /dev/null &
          echo "d1 $!" >> "$ST/pids"
          sleep 3
          tail -n 3 "$ST/d1.log" | cut -c1-200
          echo "drone 1's brain runs, handed to the person (nothing is sent to PX4). fleet-box.sh release 1 gives it to the brain." ;;
        release)
          d1_alive || { echo "drone 1's brain does not run (fleet-box.sh d1 up)" >&2; exit 1; }
          rm -f "$ST/d1/work/standby" "$ST/d1/work/human"
          echo "drone 1 is released to the brain" ;;
        take)
          d1_alive || { echo "drone 1's brain does not run: nothing to take back" >&2; exit 1; }
          : > "$ST/d1/work/human"
          echo "drone 1 is the person's again (the brain sends nothing; PX4 asked for Position mode)" ;;
        down)
          d1_alive && [ ! -f "$ST/d1/work/human" ] && { echo "the brain flies drone 1: take it first" >&2; exit 1; }
          if [ -f "$ST/pids" ]; then
            while read -r name pid; do [ "$name" = d1 ] && pid_is_ours "$pid" "$PID_RE_ANY" && kill "$pid" 2>/dev/null || true; done < "$ST/pids"
            grep -v '^d1 ' "$ST/pids" > "$ST/pids.new" || true; mv "$ST/pids.new" "$ST/pids"
          fi
          echo "drone 1's brain stopped" ;;
        *) echo "d1 up|release|take|down" >&2; exit 2 ;;
      esac ;;
    ip) need_ip; echo "$IP" ;;
  esac
  exit 0
fi

# ── on the laptop ────────────────────────────────────────────────────────────────────────────────────
# BOX is checked here, not at the top: the --on-box half runs on the box itself, over ssh, where BOX is not set
usage() { awk 'NR > 1 { if (!/^#/) exit; sub(/^# ?/, ""); print }' "$0"; }   # the head comment, up to the first line that is not one
case "${1:-}" in -h|--help|help) usage; exit 0 ;; esac
BOX=${BOX:?set BOX=user@host (or an ssh alias) of the Linux machine that runs the simulator (no default)}
cmd=${1:-}; [ $# -gt 0 ] && shift
# FLEET_BOX_SSH_OPTS: extra ssh options; mission control (rii-ui) sets "-o BatchMode=yes -o ConnectTimeout=5" so that a box
# that does not answer fails fast instead of asking for a password. Unset in a terminal: ssh behaves as usual.
# shellcheck disable=SC2086
on_box() { ssh ${FLEET_BOX_SSH_OPTS:-} "$BOX" "F_DIR=$F_DIR BOX_IP=${BOX_IP:-} bash \$HOME/$F_DIR/src/scripts/fleet-box.sh --on-box $*"; }
# The address of the box that this laptop dials (and the agents bind): BOX_IP, else the box's Tailscale address.
# shellcheck disable=SC2086
box_ip() {
  local ip=${BOX_IP:-}
  [ -n "$ip" ] || ip=$(ssh ${FLEET_BOX_SSH_OPTS:-} "$BOX" "tailscale ip -4 2> /dev/null | head -n1" || true)
  [ -n "$ip" ] || { echo "fleet-box.sh: $BOX has no tailnet address (tailscale ip -4 printed nothing): the box needs Tailscale (WSL2 + Tailscale), or set BOX_IP to an address of it that this laptop can reach" >&2; return 1; }
  echo "$ip"
}
OUT=$HERE/out/box-fleet
case "$cmd" in
  stage)
    ssh "$BOX" "mkdir -p $F_DIR/src/sim/world/bc $F_DIR/src/patrol"
    (cd "$HERE" && rsync -a --exclude target --exclude .pixi --exclude out fleet pixi.toml pixi.lock fleet.toml scripts payloads patrol "$BOX:$F_DIR/src/" \
      && rsync -a sim/world/bc/bc.json "$BOX:$F_DIR/src/sim/world/bc/")
    on_box build
    mkdir -p "$HERE/payloads/brain-px4-common/bin"
    rsync -a "$BOX:$F_DIR/src/fleet/target/release/brain" "$HERE/payloads/brain-px4-common/bin/brain"
    cp "$HERE/sim/world/bc/bc.json" "$HERE/payloads/brain-px4-common/bc.json"
    ls -la "$HERE/payloads/brain-px4-common/bin/brain"
    # every brain-px4* payload carries app -> ../brain-px4-common: check each one has what its manifest includes
    for p in "$HERE"/payloads/brain-px4*/; do
      case "$p" in *-common/) continue ;; esac
      for f in app/bin/brain app/bc.json app/run.sh brain.toml; do
        [ -e "$p$f" ] || { echo "stage: $(basename "$p") lacks $f" >&2; exit 1; }
      done
    done
    echo "stage: all $(ls -d "$HERE"/payloads/brain-px4*/ | grep -vc -- -common/) brain-px4* payloads are complete"
    # the laptop side of rii: the CLI and the twin it checks releases with
    if [ ! -x "$HERE/fleet/target/release/rii" ] || [ ! -x "$HERE/fleet/target/release/twin" ]; then
      (cd "$HERE" && pixi run --frozen cargo build --release --manifest-path fleet/Cargo.toml -p rii -p twin)
    fi ;;
  up)
    # The operator's key pair lives on this machine (out/box-fleet/operator, mode 0600, never in git); the box gets the public half.
    # The CA is here too (out/box-fleet/ca): its key never leaves this laptop. Each device gets only its own certificate and key.
    mkdir -p "$OUT"
    RII=$HERE/fleet/target/release/rii
    [ -f "$OUT/operator" ] || "$RII" keygen "$OUT/operator"
    [ -f "$OUT/ca/ca.key" ] || "$RII" pki init "$OUT/ca"
    IP=$(box_ip)
    rm -rf "$OUT/tls"; mkdir -p "$OUT/tls"
    "$RII" pki issue "$OUT/ca" --out "$OUT/tls" --host "$IP" hub-beach hub-hill d1 d2 d3 d4 operator ui
    ssh "$BOX" "rm -rf $F_DIR/tls && mkdir -p $F_DIR/tls"
    (cd "$OUT/tls" && tar -cf - hub-beach hub-hill d1 d2 d3 d4) | ssh "$BOX" "tar -C $F_DIR/tls -xf - && chmod -R go-rwx $F_DIR/tls"
    cat "$OUT/operator.pub" | on_box up "$@"
    "$0" env ;;
  down) on_box down "$@" ;;
  home) on_box home "$@" ;;
  resume) on_box resume ;;
  drone1) on_box d1 "$@" ;;
  release) [ "${1:-}" = 1 ] || { echo "only drone 1 can be released: fleet-box.sh release 1" >&2; exit 2; }; on_box d1 release ;;
  take) [ "${1:-}" = 1 ] || { echo "only drone 1 can be taken: fleet-box.sh take 1" >&2; exit 2; }; on_box d1 take ;;
  status) on_box status ;;
  env)
    IP=$(box_ip)
    mkdir -p "$OUT"
    # The registry is the one the agents read: it holds the devices' public keys, which the box made when it started.
    on_box fleet > "$OUT/fleet.toml"
    cat <<EOF
fleet file: $OUT/fleet.toml  (tailnet address of the box: $IP)
In the shell that runs rii (the operator certificate that 'up' made):
  export RII_TLS=$OUT/tls/operator RII_FLEET=$OUT/fleet.toml RII_OPERATOR_KEY=$OUT/operator RII_SITE=$HERE/patrol/site-bc RII_TWIN=$HERE/fleet/target/release/twin
  fleet/target/release/rii status
  fleet/target/release/rii run payloads/brain-px4-demo --node d2 --node d3 --node d4      # set A (the drones are standing down: docked, switched at once)
  scripts/fleet-box.sh resume                                                              # start the patrol on purpose
  fleet/target/release/rii rollout payloads/brain-px4-demo-high --skip-preflight --wind=0,0 --gust 0   # B (75 m), ~9 min; the demo profile, 3-min sorties
  fleet/target/release/rii rollout payloads/brain-px4-demo-bad  --skip-preflight --wind=0,0 --gust 0   # C: the brain exits at start, rolled back
  (the full-length releases brain-px4, -high, -bad take 25 min per rollout)
EOF
    ;;
  ui)
    # Mission control OF THE BOX (not `pixi run ui`, which is the local fleet, whose brains fly on a kinematic body): the box profile has its own
    # buttons (the demo set-up A, rollouts B C E, the flight commands), says GAZEBO · PX4 SITL, and waits as long as real sorties take.
    # --root is the fleet's folder (fleet file, rollout records), --repo is where payloads/ is.
    IP=$(box_ip)
    mkdir -p "$OUT"
    [ -f "$OUT/fleet.toml" ] || "$0" env > /dev/null
    if command -v cargo > /dev/null; then CARGO=(cargo); else CARGO=("${PIXI:-$HOME/.pixi/bin/pixi}" run --frozen cargo); fi
    "${CARGO[@]}" build --quiet --release --locked --manifest-path "$HERE/fleet/Cargo.toml" -p rii -p rii-ui --features rii-ui/zenoh
    UI=("$HERE/fleet/target/release/rii-ui" --profile box --root "$OUT" --repo "$HERE" --listen "127.0.0.1:${RII_UI_PORT:-7810}" --zenoh)
    for p in 7752 7753 7754 7741 7742; do UI+=(--zenoh-connect "tls/$IP:$p"); done
    if [ "${1:-}" = run ]; then
      [ -f "$OUT/tls/ui/ui.key" ] || { echo "no certificate in $OUT/tls (fleet-box.sh up makes it)" >&2; exit 1; }
      export RII_TLS=$OUT/tls/ui RII_FLEET=$OUT/fleet.toml RII_OPERATOR_KEY=$OUT/operator RII_SITE=$HERE/patrol/site-bc
      export RII_BOX=$BOX   # the same host for the page's ssh and for this script
      exec "${UI[@]}"
    fi
    echo "RII_TLS=$OUT/tls/ui RII_BOX=$BOX RII_FLEET=$OUT/fleet.toml RII_OPERATOR_KEY=$OUT/operator RII_SITE=$HERE/patrol/site-bc \\"
    echo "  ${UI[*]}"
    ;;
  *) usage; exit 2 ;;
esac
