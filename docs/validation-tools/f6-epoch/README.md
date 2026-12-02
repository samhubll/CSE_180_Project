# Guarded F6 epoch fault fixture

This standalone validation tool is **not a live F6 pass**. It relays global
dynamic TF to an isolated topic and can inject a bounded localization-epoch
fault only after a new, actual mission records home and a confirmed person.
Only the sole simulation/motion owner may run the live command. No truth pose,
synthetic detection or known person position is supplied to Search.

The guard and assessor are byte-for-byte copies of the reviewed offline
candidate, including their original notices and checks:

| File | SHA256 |
| --- | --- |
| `tf_epoch_fault_guarded.cpp` | `ba3711cc1f87eea78c88a6549f26ae02e4074d8af764b8a472f7f42cc3eb50f3` |
| `assess.rb` | `081dccfbc7765c847db7c2e590e4e6dc3d52e091ef7bda399b709869c4bf2393` |

`run-case.sh` derives the repository from its own location and sources that
repository's environment. Search/build paths use the resulting `CSE180_WS`.
The observer, cancellation client, history collector and guarded binary are
explicit arguments: there is no old-binary fallback. The runner refuses an
unguarded binary **before sourcing ROS or creating the case directory**.
Nounset is disabled only while the ROS environment is sourced, then restored.
The runner records its own hash and the actual input executable/source hashes.

## Build and check offline

From this repository in the course container, first read [SETUP.md](../../../SETUP.md).
Project builds still use `bash scripts/project.sh build`. This tool's separate
CMake build neither replaces nor proves the project workspace build:

```bash
# For a relocated/extracted workspace, point to the actual external overlay.
export CSE180_MRTP_SETUP=/MRTP/MRTP/install/setup.bash
set +u
source scripts/ros-env.bash
set -u
F6_BUILD=$(mktemp -d /tmp/cse180-f6-build-XXXXXXXX)
cmake -S docs/validation-tools/f6-epoch -B "$F6_BUILD"
cmake --build "$F6_BUILD" --target tf_epoch_fault_guarded -j1
"$F6_BUILD/tf_epoch_fault_guarded" --capabilities
"$F6_BUILD/tf_epoch_fault_guarded" --self-test
ruby docs/validation-tools/f6-epoch/test-assessor.rb
bash -n docs/validation-tools/f6-epoch/run-case.sh
ruby docs/validation-tools/f6-epoch/test-runner.rb \
  "$F6_BUILD/tf_epoch_fault_guarded"
```

The two binary modes return before ROS initialization. Capabilities must name
`confirmed_prerequisite_guard_v1`, report `ROS_initialized=false`, and match
the actual C++ source SHA. An existing binary built from this **exact** source
is acceptable only after that capability check; filename alone is insufficient.
The guard has 43 synthetic pre-ROS checks. The independent assessor helper has
43 adversarial synthetic cases, including missing quarantine, DELETEALL+ADD
misrepresented as clearing, bad support/time/offset, failed stopping/cleanup,
still-valid home, bad recovery and nonfinite input. Synthetic success never
constitutes positive camera or fault-handling evidence. Pending queue status
remains explicitly UNVERIFIED even for its synthetic valid baseline.
The runner helper checks five embedded Ruby blocks, Bash syntax, old-binary
refusal before environment/output creation, and relocation into a mock
repository path containing spaces. Its mock environment exits before ROS and
also exercises optional unset variables. [The offline record](offline-validation.json)
retains actual build/check results and their scope; it is not live acceptance.

Build the separately reviewed C++ observer, cancellation client and v2 history
collector from [the parent validation-tools unit](../README.md), or supply their
reviewed existing binaries explicitly:

```bash
TOOLS_BUILD=$(mktemp -d /tmp/cse180-observers-build-XXXXXXXX)
cmake -S docs/validation-tools -B "$TOOLS_BUILD"
cmake --build "$TOOLS_BUILD" --target \
  stop_action_collector cancel_mission environment_history_probe -j1
"$TOOLS_BUILD/environment_history_probe" --capabilities
```

The history capability must report source-safety protocol 2. Its deliberate
partial collection during a fault is not B3 acceptance.

## Before the root-owned live case

Use the current built source identity and a live detector owned by PID **and
start token**, with unchanged matching detector/Search confidence 0.5. Recheck
simulated clock progress, calibration/depth registration, optical TF, unique
AMCL and marker/status publishers, no existing isolated TF publisher, and no
other Search or external Nav2 motion client. The project lock cannot arbitrate
unrelated external goal senders. Search also rejects a source-identity override
that differs from its compiled identity.

Choose a **compiled geometry-derived route index**, with a first view that can
actually recognize a validation person. Known fixture positions belong only to
validation notes; nominal line of sight does not prove inference or valid
central-ROI depth. Stage an added ordinary fixture only through the owned
[scenario helper](../../../scripts/scenario-fixture.sh), retain native
before/after snapshots, verify the actual placement and the unchanged two
default people/IDs, and keep a root-owned restoration/finally procedure.

The first goal must be far enough from the actual start for the observer to
receive a new Navigate EXECUTING before SUCCEEDED. Start the reviewed exact
source-image recorder separately before motion if PPM evidence is required;
use the same CID and the new case's `mission.json`, retain its own actual exit
and flags, and inspect genuine positive images. The raw case bag also retains
RGB, depth, calibration, detections, markers, TF and action-related observer
records; the assessor does not independently decode that bag.

```bash
DETECTOR_OWNER=/path/to/actual/current/detector-owner
NEW_CASE=/path/to/absent/F6-case
COMPILED_ROUTE_INDEX=17  # Example only: review current route/actual visibility.
bash docs/validation-tools/f6-epoch/run-case.sh \
  --acknowledge-visible-positive-gazebo-case \
  "$NEW_CASE" "$DETECTOR_OWNER" "$COMPILED_ROUTE_INDEX" \
  "$F6_BUILD/tf_epoch_fault_guarded" \
  "$TOOLS_BUILD/stop_action_collector" \
  "$TOOLS_BUILD/cancel_mission" \
  "$TOOLS_BUILD/environment_history_probe"
```

`NEW_CASE` must be absent. The example route index is not a universal visibility
promise and must not be derived from known person positions in production.
The reviewer supplies and verifies the actual route/fixture context before use.

## What the case can establish

The guard requires the new mission's actual home and coherent person counts
1, 2, … from distinct source images, finite map points, depth difference at most
20 ms, age at most 5 sim seconds, at least 25 valid pixels and 25% ROI support.
The same ID must appear in a fresh marker ADD from the sole verified Search
publisher. It rechecks the proof immediately before changing TF. Missing,
expired or inconsistent proof means **no injection and an incomplete case**.

After at least one completed view and a subsequent heading, the guard modifies
only the verified AMCL publisher's `map→odom` X by +0.8 m for 2 wall seconds.
Original header stamps, rotation and other transforms are preserved. Search
and its diagnostic history consume the isolated `/validation/epoch_tf`;
global TF, AMCL, Nav2, Navigator workers and the detector remain normal.
It must witness original AMCL forwarding resume before releasing its publisher.

Injection can occur during Spin startup, an executing Spin or a stationary
phase. The first Navigate is predeclared **SUCCEEDED**; record actual active
UUIDs separately. Do not call this cancelled navigation if no Navigate was
executing. The main observer must see actual selected execution/terminal status,
all observed executing goals terminal, matching failed mission and fresh
continuous 3 sim seconds of stopped odometry/zero commands. The secondary
zero-only guard's overall action status remains UNVERIFIED.

Review the actual correction with a common fresh odom reference, invalidated
home, real confirmed-ID quarantine/archive, clearing, DELETEALL-only marker
snapshot, no post-epoch person observations or view credit, stopping and cleanup.
Regular DELETEALL+ADD snapshots do not prove clearing. The runner then uses
untouched global TF without a remap for ordinary eight-view/home recovery.
That recovery records a **new local home at the stopped fault pose**, not the
original world's starting home. Verify its real result and pose errors.

Limits are fixture 180 wall seconds, mission-result wait 210, observer 360,
zero guard 10 plus at most 30, and recovery 480. These are bounds, not observed
convergence. Timeouts, missing positives, unexpected outcomes, incomplete raw
flush, leftover goals or failed recovery stay incomplete/contradicted.
`READY_FOR_ROOT_REVIEW` is not an acceptance PASS. Nonempty pending-queue clearing
is not established by untimed status samples and stays UNVERIFIED.

Finally, the root owner must verify all owned test processes/goals stopped,
remove the owned added fixture, restore the defaults and save actual native
restoration snapshots. The runner intentionally does not mutate global person
fixtures. Do not proceed to default-world validation with a fixture left behind.
No automatic acceptance record is written by this tool.
