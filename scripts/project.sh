#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/ros-env.bash"
cd -- "$CSE180_WS"

case "${1:-help}" in
  build)
    if [[ ! -x /opt/cse180-project-venv/bin/python3 ]]; then
      printf 'The project Python environment is missing at /opt/cse180-project-venv.\n' >&2
      exit 1
    fi
    # Invoke colcon as a module so detector's console script uses the ML venv.
    python3 -m colcon build --packages-select search detector \
      --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON -DCMAKE_BUILD_TYPE=Release
    ;;
  warehouse)
    # The course RViz include shuts down the whole simulation if RViz exits.
    # Own its entire process session so Ruby GUI grandchildren cannot leak.
    warehouse_run=${2:-"/tmp/cse180-warehouse/$(date -u +%Y%m%dT%H%M%S.%NZ)"}
    if (($# >= 2)); then shift 2; else shift; fi
    exec bash "$CSE180_PROJECT_ROOT/scripts/warehouse-owned.sh" \
      "$CSE180_PROJECT_ROOT" "$warehouse_run" \
      params_file:="$CSE180_PROJECT_ROOT/search/config/warehouse.yaml" "$@"
    ;;
  detector)
    exec ros2 run detector detector --ros-args -p use_sim_time:=true
    ;;
  search)
    exec ros2 run search search --ros-args -p use_sim_time:=true -p mission_mode:=perception
    ;;
  mission)
    exec bash "$CSE180_PROJECT_ROOT/scripts/run-mission.sh" "${@:2}"
    ;;
  smoke)
    exec bash "$CSE180_PROJECT_ROOT/scripts/run-mission.sh" smoke "${@:2}"
    ;;
  rviz)
    export DISPLAY=${CSE180_DISPLAY:-:2}
    export LIBGL_ALWAYS_SOFTWARE=${LIBGL_ALWAYS_SOFTWARE:-1}
    exec ros2 run rviz2 rviz2 -d "$CSE180_PROJECT_ROOT/search/config/people.rviz" \
      --ros-args -p use_sim_time:=true
    ;;
  cancel)
    timeout 10 ros2 service call /search/cancel std_srvs/srv/Trigger '{}'
    ;;
  topics)
    ros2 topic list -t
    printf '\nNav2 actions:\n'
    ros2 action list -t
    ;;
  teleop)
    exec ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p use_sim_time:=true
    ;;
  *)
    printf 'Usage: bash scripts/project.sh {build|warehouse|detector|search|mission|smoke|rviz|cancel|topics|teleop}\n'
    ;;
esac
