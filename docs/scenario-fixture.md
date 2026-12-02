# Independent Gazebo scenario fixtures

This helper prepares **validation only**. Production search, detector and
waypoint planning never read `docs/scenarios.json` or call this script. The
catalog is the sole source of fixture model names and positions. The current
[protocol v2](added-placement-protocol.md) uses `added-combined-second-start`
for the shared E1–E4 full run. Isolated variants below remain additional,
unrun alternatives; they are not evidence that separate searches occurred.
Creating or
restoring a fixture does not certify visibility, recognition, localization,
full-route execution or scenario success.

From a project terminal inside the course Docker container:

```bash
bash scripts/scenario-fixture.sh --snapshot /tmp/new-native-poses.json
bash scripts/scenario-fixture.sh --spawn added-ordinary
# Stop/start the actual test and independently score its real full-mission JSON.
bash scripts/scenario-fixture.sh --remove added-ordinary
bash scripts/scenario-fixture.sh --restore-defaults
```

Other catalog fixtures are `added-partial`, `added-weak-pocket` and `close-pair`.
`--spawn` refuses names that already exist; it never enables automatic Gazebo
renaming. `--remove default-world` is rejected. Restoration sets the two default
model poses from the catalog and removes only catalog fixture names recorded
as created by this helper. An ownership ledger under ignored
`setup-logs/fixtures/owned-entities.json` also records native IDs after successful
verification. An existing matching name with a different or absent ownership
record is a blocker, not permission to delete someone else's model.

Coordinate changes are confined to Gazebo `/world/warehouse/create`, `/remove`
and `/set_pose`. The helper sends no ROS goals, velocities, initial poses,
detections or TF. `CSE180_FIXTURE_WORLD` may select another simple world name;
the default is `warehouse`. The robot remains under the single simulator
owner's control. Do not place people during a scored search unless that
variation was explicitly preregistered; ordinary added-person scenarios are
prepared before starting a fresh full mission.

The installed gz-msgs10 protobuf schema was inspected directly:

```text
/opt/ros/jazzy/opt/gz_msgs_vendor/share/gz/gz-msgs10/protos/gz/msgs/entity_factory.proto
/opt/ros/jazzy/opt/gz_msgs_vendor/share/gz/gz-msgs10/protos/gz/msgs/entity.proto
/opt/ros/jazzy/opt/gz_msgs_vendor/share/gz/gz-msgs10/protos/gz/msgs/pose.proto
```

The helper finds the catalog standing model's URI in the installed warehouse
SDF, resolves its original Fuel SDF from the local cache, and submits a new
model using `sdf`, the exact catalog `name`, `allow_renaming:false` and the
world-frame `pose`. Mesh URIs are resolved to cached absolute files, and their
hashes are retained with `template-resolved.sdf` in the evidence directory.
No model download is silently substituted. `CSE180_FIXTURE_TEMPLATE_SDF` may
explicitly choose a different local SDF; `CSE180_FIXTURE_WORLD_SDF` and
`CSE180_FIXTURE_FUEL_CACHE` may select the matching installed world/cache.
Those choices and the actual template/resource hashes remain in the plan.
Removal identifies the exact model name with `type:MODEL`. Each Boolean service
reply must actually contain `data: true`; a successful command exit alone is
insufficient. A true reply only acknowledges the request. The helper then
checks native pose-topic snapshots until insertion/removal is observed.

Every mutation gets a unique ignored directory in `setup-logs/fixtures/` with
the invocation, catalog hash, exact protobuf request files, bounded service
replies and native before/after snapshots. Each service has a 12 wall-second
outer bound and five-second Gazebo request timeout. Each native snapshot has
an eight-second bound. Up to eight after-state observations are retained,
with a 0.2-second orchestration pause between attempts. The helper verifies
3D placement error at most 0.01 m and wrapped yaw error at most 0.01 rad.
These fixture tolerances are separate from the fixed 0.5 m person-scoring
criterion and the production mission's navigation gates.

Snapshot destinations and sidecars refuse overwrite. The native snapshot
contains the first complete JSON message; the full raw byte stream is retained
because Gazebo may deliver another message while `-n 1` shuts down. Mutation
results explicitly set `mission_or_detector_success_claimed:false`. Partial
service failures retain their evidence and ownership of acknowledged creates;
check those records before recovery. A missing default model must be repaired
by restoring/relaunching the actual default world, not by inventing a model.

The three required added-person placements still need camera inspection. In
particular, the locked partial case requires a full head and contiguous upper
torso visible while the shelf hides some lower body. A blocked spawn,
intersection or failure to achieve that condition remains a setup failure;
it cannot be relabeled as a passed limitation diagnostic.

## Offline checks performed before live use

## Retained live failure and focused correction

The first live spawn attempt failed to insert the requested model despite a
true service acknowledgement. Evidence remains in
`setup-logs/fixtures/20261201T072637Z-spawn-added-ordinary-syPGOP`; its ownership
entry had no native ID. Gazebo reported that cloning the original `body` child
failed because that name already existed. The helper correctly returned a
failed native-state verification rather than claiming a spawned person.

The [Gazebo 8 entity manager](https://github.com/gazebosim/gz-sim/blob/gz-sim8/src/EntityComponentManager.cc)
propagates the no-renaming option into recursive children. Enabling renaming
instead also suffixes the requested root name. The corrected helper therefore
uses the original cached SDF, whose separate
[UserCommands creation path](https://github.com/gazebosim/gz-sim/blob/gz-sim8/src/systems/user_commands/UserCommands.cc)
creates a fresh exact-name top-level model. This avoids recursive cloning;
it does not relax the native root-name or pose checks. The corrected path
still requires a successful live insertion/removal test before acceptance.

A separate, explicitly synthetic copy under `/tmp/cse180-fixture-offline-*`
replaced the Gazebo executable and disabled ROS sourcing. It exercised request
creation, exact names/poses, successful removal and default restoration,
duplicate-name refusal, snapshot overwrite refusal and refusal to remove an
unowned matching name. Those checks passed. They do not prove a live factory
request succeeds or that a person is visible; no live ROS/Gazebo command was
issued for this helper's implementation checks.

A separate read-only C++ audit included the existing coverage-map grid code
and read fixture coordinates from the catalog. On the installed warehouse PGM,
the added ordinary, partial and weak-pocket centers are all known-free. Their
exact distances to blocked cell rectangles are approximately 1.986 m,
0.320 m and 1.160 m, respectively. The partial center's smaller clearance
makes actual model intersection and camera visibility checks especially
important. These are floor geometry observations, not spawn or detector PASS
results. Temporary audit source/output are
`/tmp/cse180-scenario-floor-audit.cpp` and
`/tmp/cse180-scenario-floor-audit.jsonl`.
