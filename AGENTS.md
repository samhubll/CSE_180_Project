# Project context

This Git repository is a source folder inside the CSE180 ROS 2 Jazzy workspace,
not a standalone colcon workspace. In the course Docker container:

- Repository: `/MRTP/CSE180/src/CSE_180_Project`
- Workspace: `/MRTP/CSE180`
- MRTP overlay: `/MRTP/MRTP/install/setup.bash`
- Python ML environment: `/opt/cse180-project-venv`

Read `SETUP.md` before building. Use:

```bash
bash scripts/project.sh build
```

The script sources ROS and the overlays, enters the correct workspace, and
uses `python3 -m colcon` so the detector's entry point uses the ML environment.
When running from a Windows host shell, execute Linux commands through
`docker exec mrtp-jazzy` or use the provided VS Code tasks. Do not try to run
ROS commands directly in Windows PowerShell.

`ROADMAP.md` records implementation milestones and acceptance checks.
`CODEX_START.md` contains the initial task prompt. Check off roadmap items
only after observing the stated behavior and record unverified work honestly.

# Assignment constraints

- The `search` node must be C++. Python is allowed only for `detector`.
- Run simulation-facing nodes with `use_sim_time:=true`.
- Preserve source-image headers in detections. Use the image timestamp for
  TF2 person localization, not a latest transform while the robot is turning.
- Read the original assignment in `README.md`; it is the project specification.
- `search` includes source-time perception and optional full/smoke mission
  modes. Use the current acceptance evidence to describe verified behavior;
  implementation or a short smoke run alone does not prove a full mission.
- Do not hardcode known person locations into the search algorithm or invent
  detector-range measurements, localization accuracy, or report results.

# Useful entry points

- `search/src/search.cpp`: C++ source-time perception and mission integration.
- `search/src/mission_controller.cpp`: supervised mission states and scan evidence.
- `search/src/navigator_worker.cpp`: isolated MRTP Navigator action calls.
- `detector/detector/detector_node.py`: CPU YOLO person detections.
- `scripts/project.sh`: build, warehouse, detector, search, topics, teleop.
- `setup-logs/`: local runtime checks; ignored by Git.

MRTP Navigator's header is at
`/MRTP/MRTP/src/navigation/include/navigation/navigation.hpp`. Its methods
spin internally, so consider executor ownership before integrating a mission.

# Version control

The user authorizes committing and pushing project changes after each completed
unit of work. Commit all project changes in logical order, including source,
documentation and concise validation evidence. Respect `.gitignore` for raw
logs, model weights and generated build files. Push the current branch to its
configured remote after committing.
