# sourced, not executed: no set -e / set -u here, the script that sources this file decides.
# Sourced by the scripts that keep a pids file (env.sh, swarm-box.sh, fleet-box.sh). A pid in such a file can be stale: after a
# reboot or a crash the number may belong to an unrelated process. So nothing is signalled before its command line says it is
# still one of ours. Works with /proc (Linux) and without it (macOS: ps), and under set -e / set -u / pipefail.

PID_RE_AGENT='(^|/)rii-agent( |$)'     # what rii-agent's command line looks like
PID_RE_BRAIN='(^|/)brain( |$)'         # ... and the brain's

# pid_cmdline PID: the command line of PID, empty when there is no such process
pid_cmdline() {
  if [ -r "/proc/$1/cmdline" ]; then tr '\0' ' ' < "/proc/$1/cmdline"; else ps -p "$1" -o command= 2> /dev/null; fi
}

# pid_is_ours PID REGEX: PID is a number above 1 and its command line matches REGEX (an extended regular expression)
pid_is_ours() {
  local cmd
  case "$1" in '' | *[!0-9]*) return 1 ;; esac
  [ "$1" -gt 1 ] || return 1
  cmd=$(pid_cmdline "$1")
  [[ $cmd =~ $2 ]]
}

# pids_ours FILE REGEX: print the pids of FILE ("pid" or "name pid" per line) that are still ours. A live process that is
# not ours is skipped with one line on stderr, a dead one silently. Always returns 0.
pids_ours() {
  local f=$1 re=$2 a b pid cmd
  [ -f "$f" ] || return 0
  while read -r a b _ || [ -n "$a" ]; do
    pid=${b:-$a}
    [ -n "$pid" ] || continue
    if pid_is_ours "$pid" "$re"; then
      echo "$pid"
    else
      case "$pid" in *[!0-9]*) echo "pids: '$pid' in $f is not a pid: skipped" >&2; continue ;; esac
      cmd=$(pid_cmdline "$pid")
      [ -z "$cmd" ] || echo "pids: pid $pid in $f is not one of ours (it runs: ${cmd:0:60}): not touching it" >&2
    fi
  done < "$f"
  return 0
}

# pids_stop FILE REGEX [GRACE]: TERM every pid of FILE that is still ours. With a GRACE (seconds): wait that long, then KILL
# the ones that are still there. The file itself is left to the caller.
pids_stop() {
  local mine pid
  mine=$(pids_ours "$1" "$2")
  for pid in $mine; do kill "$pid" 2> /dev/null || true; done
  [ -n "${3:-}" ] || return 0
  sleep "$3"
  for pid in $mine; do if pid_is_ours "$pid" "$2"; then kill -9 "$pid" 2> /dev/null || true; fi; done
}
