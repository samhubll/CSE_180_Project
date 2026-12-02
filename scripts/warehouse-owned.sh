#!/usr/bin/env bash
# Launch the course warehouse in an owned session; keep RViz independent.
set -eo pipefail
[[ $# -ge 2 ]] || { echo 'Usage: warehouse-owned.sh PROJECT_ROOT NEW_RUN_DIR [COURSE_LAUNCH_ARGS...]' >&2;exit 2; }
project=$(realpath -- "$1");run=$2;shift 2
# The course container's local noVNC desktop uses the Unix socket on :2.
# A host X server can be selected explicitly with CSE180_DISPLAY.
export DISPLAY=${CSE180_DISPLAY:-:2}
export LIBGL_ALWAYS_SOFTWARE=${LIBGL_ALWAYS_SOFTWARE:-1}
source "$project/scripts/ros-env.bash"
exec 9>/tmp/cse180-project-warehouse.lock
flock -n 9 || { echo 'Another owned project warehouse is running' >&2;exit 2; }
# Read-only refusal, never automatic adoption/killing of an unowned simulator.
# Match argv data, including Gazebo Ruby's single-argument process self-title.
for path in /proc/[0-9]*/cmdline; do
 [[ -r "$path" ]] || continue
 args=();mapfile -d '' -t args < "$path" 2>/dev/null || continue
 found=false
 # Check the observed single-argument title only at argv[0], not shell text.
 [[ ${args[0]:-} == 'gz sim '* ]] && found=true
 for ((i=0;i<${#args[@]};++i)); do
  executable=${args[i]##*/}
  if [[ $executable == ros2 && ${args[i+1]:-} == launch &&
        ( ( ${args[i+2]:-} == gazeboenvs && ${args[i+3]:-} == tb4_warehouse.launch.py ) ||
          ( ${args[i+2]:-} == search && ${args[i+3]:-} == warehouse.launch.xml ) ) ]]; then
   found=true
  fi
  [[ $executable == gz && ${args[i+1]:-} == sim ]] && found=true
 done
 if [[ $found == true ]]; then
  pid=${path#/proc/};pid=${pid%/cmdline}
  printf 'Existing simulator/warehouse process requires review: PID %s\n' "$pid" >&2
  exit 2
 fi
done
helper=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)/owned-session.sh
# Forced final values preserve separate RViz and simulation time. The caller
# may supply params_file/headless/spawn arguments as ordinary argv, never eval.
printf 'Warehouse logs and ownership evidence: %s\n' "$run"
printf 'Use Ctrl-C in this terminal to stop its owned simulation processes.\n'
exec bash "$helper" "$run" -- ros2 launch search warehouse.launch.xml \
 "$@" use_rviz:=False use_sim_time:=true
