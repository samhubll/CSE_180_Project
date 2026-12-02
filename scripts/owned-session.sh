#!/usr/bin/env bash
# Own one process session; cleanup signals only verified owned PID/start tokens.
set -euo pipefail
set +m
[[ $# -ge 3 && $2 == -- ]] || { echo 'Usage: owned-session.sh NEW_RUN_DIR -- COMMAND [ARG...]' >&2; exit 2; }
run=$1; shift 2
[[ ! -e "$run" ]] || { echo 'Refusing an existing evidence directory' >&2; exit 2; }
mkdir -m 700 -p -- "$run"
run=$(realpath -- "$run")
printf '%s\n' "$BASHPID" > "$run/owner.pid"
printf '%q ' "$@" > "$run/command.txt"; printf '\n' >> "$run/command.txt"
# /proc stat fields after the closing comm ')' begin with state (field3).
read_process() {
 local pid=$1 line rest key real effective other
 [[ $pid =~ ^[1-9][0-9]*$ && -r /proc/$pid/stat ]] || return 1
 IFS= read -r line < "/proc/$pid/stat" || return 1
 rest=${line##*) }
 local -a fields
 read -r -a fields <<< "$rest"
 [[ ${#fields[@]} -ge 20 ]] || return 1
 proc_state=${fields[0]};proc_ppid=${fields[1]};proc_sid=${fields[3]};proc_start=${fields[19]}
 proc_uid=
 while read -r key real effective other; do
  if [[ $key == Uid: ]]; then proc_uid=$effective;break;fi
 done < "/proc/$pid/status" 2>/dev/null || return 1
 [[ $proc_uid =~ ^[0-9]+$ ]]
}
read_process "$BASHPID"
printf '%s\n' "$proc_start" > "$run/owner.start_ticks"
declare -A owned_start=()
root_pid=; root_start=; session_id=; proxy_pid=; cleaned=false
log() { printf '%s\t%s\n' "$(date -u +%Y-%m-%dT%H:%M:%S.%NZ)" "$*" >> "$run/process-events.tsv"; }
remember() {
 local pid=$1
 if [[ ${owned_start[$pid]:-} != "$proc_start" ]]; then
  owned_start[$pid]=$proc_start
  log "discovered pid=$pid start=$proc_start ppid=$proc_ppid sid=$proc_sid uid=$proc_uid"
 fi
}
refresh() {
 [[ -n $session_id ]] || return 0
 local path pid parent round
 # The fresh session persists across the observed shell->orphan GUI case.
 # Record every known descendant as well, including an observed new session.
 for path in /proc/[0-9]*/stat; do
  pid=${path#/proc/};pid=${pid%/stat}
  read_process "$pid" || continue
  [[ $proc_uid == "$EUID" && $proc_sid == "$session_id" ]] && remember "$pid"
 done
 for round in 1 2 3; do
  for path in /proc/[0-9]*/stat; do
   pid=${path#/proc/};pid=${pid%/stat}
   read_process "$pid" || continue
   [[ $proc_uid == "$EUID" ]] || continue
   parent=$proc_ppid
   if [[ -n ${owned_start[$parent]:-} ]]; then
    local child_start=$proc_start child_ppid=$proc_ppid child_sid=$proc_sid child_uid=$proc_uid
    if read_process "$parent" && [[ $proc_start == "${owned_start[$parent]}" ]]; then
     proc_start=$child_start;proc_ppid=$child_ppid;proc_sid=$child_sid;proc_uid=$child_uid
     remember "$pid"
    fi
   fi
  done
 done
 return 0
}
verified_alive() {
 local pid=$1
 read_process "$pid" && [[ $proc_uid == "$EUID" && $proc_state != Z && $proc_start == "${owned_start[$pid]:-}" ]]
}
signal_owned() {
 local sig=$1 pid
 refresh
 for pid in "${!owned_start[@]}"; do
  if verified_alive "$pid"; then
   log "signal=$sig pid=$pid verified_start=$proc_start sid=$proc_sid"
   kill "-$sig" "$pid" 2>/dev/null || true
  fi
 done
}
remaining() {
 local pid found=false
 for pid in "${!owned_start[@]}"; do
  verified_alive "$pid" && found=true
 done
 [[ $found == true ]]
}
wait_phase() {
 local seconds=$1 began=$SECONDS
 while (( SECONDS-began < seconds )); do
  refresh
  remaining || return 0
  sleep 0.2
 done
 return 1
}
cleanup() {
 local rc=$? pid survivors=0
 [[ $cleaned == false ]] || return
 cleaned=true;trap - EXIT;trap '' INT TERM;set +e
 # Snapshot before asking launch to exit, so later orphan PID tokens remain.
 refresh
 if [[ -n $root_pid ]] && verified_alive "$root_pid"; then
  log "signal=INT pid=$root_pid verified_start=$proc_start launcher_first=true"
  kill -INT "$root_pid" 2>/dev/null
 fi
 if ! wait_phase 10; then signal_owned TERM;fi
 if ! wait_phase 5; then signal_owned KILL;fi
 wait_phase 2
 : > "$run/survivors.tsv"
 for pid in "${!owned_start[@]}"; do
  if verified_alive "$pid"; then
   printf '%s\t%s\t%s\n' "$pid" "$proc_start" "$proc_sid" >> "$run/survivors.tsv"
   ((survivors+=1))
  fi
 done
 if [[ -n $proxy_pid ]]; then
  # setsid --wait exits once its root child exits. Avoid blocking if it does not.
  if kill -0 "$proxy_pid" 2>/dev/null; then
   log "setsid_proxy_still_alive pid=$proxy_pid"
   ((survivors+=1))
  else
   wait "$proxy_pid" 2>/dev/null
  fi
 fi
 printf '%s\n' "$rc" > "$run/requested-exit.status"
 printf '%s\n' "$survivors" > "$run/live-survivor-count"
 (( survivors == 0 )) || rc=125
 printf '%s\n' "$rc" > "$run/final.exit"
 exit "$rc"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
# Reset the background shell's inherited signal dispositions before the new
# session. Force a fork so the recorded child is always the session leader.
env --default-signal=INT,TERM setsid --fork --wait bash -c '
 ready=$1;shift
 IFS= read -r line < /proc/$$/stat
 rest=${line##*) };read -r -a fields <<< "$rest"
 printf "%s %s %s\n" "$$" "${fields[19]}" "${fields[3]}" > "$ready"
 exec "$@"
' _ "$run/session.ready" "$@" 9>&- > "$run/launch.log" 2>&1 &
proxy_pid=$!
for attempt in {1..100}; do
 [[ -s "$run/session.ready" ]] && break
 kill -0 "$proxy_pid" 2>/dev/null || break
 sleep 0.02
done
[[ -s "$run/session.ready" ]] || { log 'session_never_became_ready';exit 125; }
read -r root_pid root_start session_id < "$run/session.ready"
[[ $root_pid == "$session_id" && $root_start =~ ^[0-9]+$ ]] || exit 125
owned_start[$root_pid]=$root_start
log "owned_session leader=$root_pid start=$root_start sid=$session_id"
while kill -0 "$proxy_pid" 2>/dev/null; do refresh;sleep 0.2;done
if wait "$proxy_pid"; then command_rc=0;else command_rc=$?;fi
proxy_pid=
exit "$command_rc"
