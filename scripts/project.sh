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
    if pgrep -f '[r]os2 launch gazeboenvs tb4_warehouse.launch.py' >/dev/null; then
      printf 'The warehouse launch is already running. View it at http://localhost:8080/vnc.html\n'
      exit 0
    fi
    # The course RViz include shuts down the whole simulation if RViz exits.
    # Run the project display separately so GUI restarts cannot stop a mission.
    exec ros2 launch gazeboenvs tb4_warehouse.launch.py use_rviz:=False use_sim_time:=true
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
