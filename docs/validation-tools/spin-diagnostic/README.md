# Separate Gazebo Spin diagnostic sources

These files reproduce the bounded **diagnostic procedure**, separately from
production search. They are outside the production source identity and inherit
`docs/validation-tools/COLCON_IGNORE`. Build into a new `/tmp` directory. This
directory is not a new workspace package or autonomous recovery implementation.

The runner sends only fixed MRTP Spin +pi/2 then -pi/2, retaining Nav2's installed
collision checks. It never launches a world, sends a translation goal, resets a
pose or uses Native positions for motion. An existing warehouse must be owned
by the tracked `scripts/warehouse-owned.sh` / `owned-session.sh`. The runner
checks that owner's PID/start token, source identity and the project motion
lock before starting its own recorders. It cancels and reaps only its own worker
and collectors; it does not stop the warehouse or detector.

`stationary_gate.cpp`, `future_odom.hpp` and `test_future_odom.cpp` are exact
copies of the final private alpha4-option-v2 sources. A benign future odometry
sample is deferred without advancing stopped credit, while invalid/stale data
still fails. The source's historical opening comment says “read-only”: more
precisely, it sends no goals, velocity commands, pose resets or truth, but its
optional no-motion service requests legitimately update AMCL. Acknowledgements
are never stop or localization-health proof.

The private calibration worker/cancel sources, their tiny headers and two pure
tests are copied exactly. Although that historical worker also supports other
modes, **this runner dispatches only Spin** and the cancel helper receives only
`action:=spin`. These tools remain separate from production search.

## Build and pure checks

From the repository in the course Docker container:

```bash
source scripts/ros-env.bash
cmake -S docs/validation-tools/spin-diagnostic -B /tmp/cse180-spin-tools \
  -DCMAKE_BUILD_TYPE=Release -DSPIN_DIAGNOSTIC_LOW_MEMORY=ON
cmake --build /tmp/cse180-spin-tools -j2
ctest --test-dir /tmp/cse180-spin-tools --output-on-failure

# NativeV2 uses the existing parent target; CameraV5 is built above
# by this subdirectory from ../source_image_capture_v5.cpp.
cmake -S docs/validation-tools -B /tmp/cse180-validation-tools \
  -DCMAKE_BUILD_TYPE=Release
cmake --build /tmp/cse180-validation-tools \
  --target native_pose_capture -j2
```

The new subdirectory supplies its own `source_image_capture_v5` target, with
`SOURCE_IMAGE_CAPTURE_SHA` computed from the canonical source. The parent
validation-tools CMake has no CameraV5 target.

The default `SPIN_DIAGNOSTIC_LOW_MEMORY=ON` adds `-O0` only to these separate
build targets; pure temporal assertions remain enabled even under Release.
Compiler, flags, file paths and linked-library versions can change ELF hashes.
**Rebuilding these sources does not claim to recreate historical ELF bytes.**
Record new executable hashes for every new experiment; the runner does so in
its output protocol. These pure tests initialize no ROS nodes.

## Prospective run

First launch the normal warehouse and detector using the existing setup
instructions. `OWNED_WAREHOUSE_RUN` below is the exact directory containing
`owner.pid`, `owner.start_ticks` and `command.txt` from `warehouse-owned.sh`.
There must be no search mission or other motion controller. Review the world,
collision configuration, desired comparison and source profile before running.
Use a fresh output directory, and preserve failed attempts.

```bash
identity=$(ruby scripts/acceptance-results.rb --identity)
bash docs/validation-tools/spin-diagnostic/run.sh --gazebo-two-spin \
  "$PWD" /absolute/path/to/owned-warehouse \
  /tmp/new-two-spin-run /tmp/cse180-spin-tools \
  /tmp/cse180-validation-tools "$identity"
```

The final optional `--alpha4-course-default` argument is an explicit private
comparison only: require an actual original alpha4 of 0.001, set only alpha4 to
the course value 0.2, verify every other AMCL parameter unchanged, and restore
0.001 with complete readback on success or failure. It does not edit YAML or
production source. Define the numerical criteria **before** that experiment;
a different inherited particle filter is not an isolated A/B trial. A failed
restore leaves `NEEDS_ROOT_INTERVENTION.txt` and a nonzero result.

Every simulation-facing executable receives `use_sim_time:=true`. The gate
requires progressing clock and fresh odometry, scan, RGB, depth, calibration
and local costmap. Baseline and each post-action gate require at least three
simulated seconds stopped at <=0.01 m/s and <=0.02 rad/s; two no-motion
acknowledgements are separated by simulated time. Each stopped tail lasts ten
simulated seconds. Future odometry does not earn credit, gaps/invalid data
fail, and successful action results are followed by actual stopped evidence.
CameraV5 captures empty and nonempty arrays. Ten raw topics, including particle
cloud and Spin action statuses, must arm before this sequence. Native and
camera captures run for a fixed 180 wall seconds and normally finish naturally.

The shell uses real monotonic deadlines and exact PID/start ownership for
signals. Failure cancels Spin before retiring the worker, attempts independent
stopped proof and restores an explicitly changed alpha4. SIGKILL, shell death
or an unavailable parameter server can prevent verified cleanup; never treat a
missing exit or restore receipt as success. No test or syntax check proves this
portable derivative completed a live run. The isolated build completed all four
ROS executables; four CTest cases passed (279 CameraV5 policy checks and
37 gate/worker/cancel boundary checks). Eleven additional offline shell/Ruby
syntax, argument-refusal and actual closed parameter-readback checks passed.
The exact receipt is [validation.json](validation.json).

## Source provenance and analysis limits

Exact copied source SHA-256 values:

| File | SHA-256 |
|---|---|
| stationary_gate.cpp | `3c9381bea73646c7af9c0ef4311a984a122d1576e18dd35a88a3040d0092ff1d` |
| future_odom.hpp | `3290b053240059d9264a12d65a21c0379e9b1490418cc8dac9e4099234654d2f` |
| test_future_odom.cpp | `1197dbfbcecf14b8ca77bc72525c994d48e536efff68383c4796e75ce4768c00` |
| navigator_worker.cpp | `054ad58644ec2db042afb7147ab118bba1b4a8fa4227ca46a7d28d4d6e15359a` |
| backup_parameters.hpp | `2286ae2afcf99ae8911cf67f744f70a74e3c93f40a48f779b8f78b8974889e6b` |
| cancel_backup.cpp | `b90a77a4c10c7bca8057eb564e735862e51880a48a631b738ccd82b5193465b8` |
| cancel_action.hpp | `319111f2d90e8bf1e2e5265e19677f694b36da144930069a59d0ac0a09daaafd` |
| test_backup_parameters.cpp | `ae121ffb55336b6ec6458f9e3d38f12b956766c719c7675d299d937147e34f4c` |
| test_cancel_action.cpp | `e7a21d5a9045df14971e76590eb25e28b5e4492cd3453e7e7fe3a893148baa63` |

The gate's historical alpha4-v2 ELF was `d8d7db55…`, built with `-O0`;
this is a provenance reference, not the expected hash of a rebuild. Historical
V5 used the preceding gate before the future-odometry deferral fix. Its actual
recordings and claims remain separately identified in
[the rotation diagnostic](../../amcl-rotation-diagnostic-20261202.md).

A future run produces new evidence, not a replayed historical result. Closed
raw data, exact source-time scan metrics, actual particle support and separately
sealed Native postscores are needed to assess recovery. No source-header match
is implied for particle clouds: Nav2 stamps them with processing `node.now`,
while AMCL uses the scan header. Post-resampling uniform weights do not recover
pre-resampling likelihoods. Successful Spin, a clean capture or low covariance
alone proves neither absolute accuracy, usable person range, mission success
nor warehouse coverage. Full offline likelihood-pipeline portability remains
separate; private absolute-path analysis imports are not presented as portable
entry points here.
