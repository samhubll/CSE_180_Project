# Navigator startup and corrective-pose validation

These records distinguish diagnostics, incomplete smoke runs and required full
missions. No full route or home-return PASS follows from them. Raw evidence is
under `/tmp/cse180-validation/` and `/tmp/cse180-real-parent-clock/`; retained
JSON summaries include hashes. All live robot-side collectors are C++; Bash
orchestrates processes and Ruby summarizes saved data. Movement is Gazebo-only.

## Observed transport failure

The first full run stopped at 5/576 views with supported scan residuals above
the recovery-entry cap. The cap was expanded only for a stopped, bounded
recovery attempt; strict readiness remained median 0.20 m / p90 0.50 m.
Subsequent smoke runs exposed a separate Navigator startup failure: a worker
discovered the clock publisher and had an active ROS clock but received zero
clock samples for its entire ten-second startup deadline. The parent continued
receiving clock, camera and laser data. Failed runs remain failures.

Twenty fresh-process diagnostics with temporary startup executors, ten with
persistent executors, three direct installed-worker zero-angle Gazebo spins,
and six small ROS-parent fork comparisons all received clock data. They did
not reproduce the failure under the actual search-parent workload. The
sources and commands are in `docs/validation-tools/`; the direct zero-angle
spins requested no translation and are not mission/coverage evidence.

A separate descriptor audit found 13 DDS sockets and three shared-memory
handles without close-on-exec. The child now closes descriptors above stderr
before exec. A real C++ fork test verifies ordinary/high-numbered descriptors,
standard streams and the unaffected parent. This fixes a descriptor leak;
the next real smoke still received no worker clock data, so it did not solve
the observed clock-delivery problem by itself.

An exact copied search executable then ran genuine camera/depth/detector/TF
subscriptions with an alternate **no-action diagnostic child**. That child
used the actual Navigator as its first node. After five seconds without clock
data it added explicit best-effort/reliable clock subscribers and a control
node; all still received zero samples. It never sent a motion/pose command or
service request. The parent correctly failed instead of crediting a mission.

Changing only the child's `FASTDDS_BUILTIN_TRANSPORTS` setting gave:

| Configuration under the same search binary | Attempts | Advancing clock |
| --- | ---: | ---: |
| Default, first and repeated cases | 4 | 0 |
| UDPv4, first and repeated cases | 4 | 4 |

The parent binary hash was identical in all four cases. See
[`clock-transport-20261201.json`](data/clock-transport-20261201.json). Installed
Fast DDS was 2.14.6. Its [official environment-variable documentation](https://fast-dds.docs.eprosima.com/en/v2.14.6/fastdds/env_vars/env_vars.html#fastdds-builtin-transports)
describes the default UDP/shared-memory combination and the UDPv4-only setting.
This comparison identifies a working transport configuration; it does not
identify the underlying DDS defect or measure general reliability.

The production Navigator worker now requests UDPv4 before ROS initialization.
The parent perception node and detector keep their existing configuration.
Clock startup still requires an active ROS clock, advancing samples, no rewind
and a fresh update; no system-time substitute is used.

## Actual scans, drift and failed home return

The UDP smoke at source `14752a7e26d555757ad615b8177469cd3d33490c34daf932c54abc1976c86f53`
completed 12/16 views. All 16 worker records had advancing clock samples
(maximum startup 2.949498 wall seconds). A tight viewpoint initially passed
arrival at 0.017684 m xy error, then lost its 0.05 m gate and waited until
the view timed out. The view did not receive false credit. The fix adds a
one-second persistent-loss check using fresh, strictly healthy, stopped
control samples. It corrects the same target/heading and starts an entirely
new settle/dwell/source-image sequence. Consumed retries survive successful
arrivals and reset only after the view completes.

The next smoke, source
`73c5c8179f18f38af06444ef744f3436f11a5ef1c193b31a7d38f09d7b14a653`,
completed all 16 views and exercised a correction at 0.057342 m xy error.
One Nav2 goal-response send timed out; the parent eventually cancelled the
worker at its 240-second navigation deadline and retried. Sensor processing
continued. This is an observed response-delivery failure, not an unreachable
waypoint or a successful first attempt.

At the final failed home gate, xy error was 0.054583 m and yaw error
0.118516 rad. The declared yaw limit remained 0.10 rad, so status was `failed`.
The result reported stopped motion, cancellation responses, worker reaping
and original Nav2 parameter restoration. Independent shutdown acceptance is
still pending. Actual duration was 464.510892 wall /
443.601 simulated seconds; this was a two-stop smoke, not a full mission.

The next implementation gives worker action endpoints a three-second startup
discovery interval, records `awaiting_goal_response` before MRTP's send wait,
and separately bounds acceptance at 15 wall seconds. It uses a 0.05 rad inner
Nav2 home-yaw goal for the unchanged 0.10 rad final gate and uses absolute
map-frame navigation for home-yaw corrections. The resumed smoke below
exercised its startup/action path; the changed home-return behavior was not
reached and remains unverified.

## Resumed smoke: settled-position gate failure

The resumed two-stop run at source
`b349b1e1c8e814e0d0e31cbf1564e64a222473eaea982542f4411a833f6d69ba`
failed **15/16 views**, with waypoint 2 / heading 7 uncompleted. Its 18 actual
actions reported success; all 18 worker records had advancing simulated clock,
with maximum startup **3.010955 wall seconds** and maximum first-positive
clock time **2.422389 seconds**. These action outcomes did not override the
achieved-pose/source-image scan gates.

At that final heading, an initial stopped correction was triggered at
**0.050951 m** xy error against the **0.05 m** gate. The corrective navigation
then reported success and arrival passed at **0.034312 m xy / 0.034206 rad
yaw** error. During settling, position again crossed the gate. The next
recorded correction request was at **0.050065 m xy / 0.034884 rad yaw**; both
available action attempts had been consumed, so the mission failed explicitly
with `view_pose_correction_attempts_exhausted`. No sixteenth view was credited.
These records show loss of the localized position gate after arrival; they do
not isolate physical movement versus a localization-estimate change as its
cause.

The result reported **337.755255 wall / 288.180 simulated seconds**, stopped
motion, received cancellation responses, worker reaping and restored original
Nav2 parameters. Independent shutdown/action acceptance remains separate.
Home was recorded from legitimate localization, but **return was not reached**:
its `unverified` action result and negative error sentinels are not measured
home errors. There were no confirmed people in this southern subset.
An offline check of the 15 credited view records found **53 unique source
images**, valid per-view pose/speed/time gates and at least **2.002 simulated
seconds** source-time dwell. This does not credit the failed view or a full
mission. The [failure summary](data/smoke-settled-position-failure-20261201.json)
pins the actual result/events/log hashes under
`/tmp/cse180-validation/20261201-recovery-10/smoke/`. An identical raw mirror
is preserved under ignored `setup-logs/final/20261201-recovery-10/`; each JSON
summary names and verifies its mirrored evidence paths as well.

## Observed source-time transport during this run

A separate C++ `environment_history_probe` completed **90.009205 wall seconds**
of collection, reporting **A4 contract PASS and B3 motion/source contract PASS**
for that same `b349...` production context. All **142 eligible arrays** matched
RGB headers, matched depth at **0.000 s** delta and obtained image-time TF;
54 were received from moving source poses and 88 from stationary poses. Two
earlier arrays were explicitly excluded below the predeclared **0.5 simulated
second** collector warmup source floor, with their unavailable TF/history
details retained. There were no post-warmup matching rejections, malformed
arrays, duplicate/reordered arrays or invalid marker records.

Measured output was **2.000 source-span images/s**; arrival age was
**0.291 s median / 0.321 s p95 / 0.360 s maximum** in simulated time. The
collector verified `/amcl_pose` and its reliable/transient-local publisher,
the map/calibration/TF chain and actual simulated-time parameters. All 142
arrays were **empty**; the 19 marker snapshots contained no confirmed IDs.
This is not positive-person localization, positive-box header, confirmation,
nonempty-marker rendering or accuracy evidence. The collector's own source
hash and caller-supplied production context are recorded separately in
[source-time-contract-20261201.json](data/source-time-contract-20261201.json).
Its PASS does not make the failed smoke successful or validate later behavior
changes.

## Next Nav2 policy correction — live validation pending

The course's post-run parameter snapshot retained a stateful goal checker and
**0.5 m** progress radius. Jazzy's stateful goal checker can latch xy success
while finishing yaw; its progress checker resets the progress deadline after
sufficient xy movement. These mechanisms explain why action success and a
centimetre-scale settled-pose gate need separate treatment, without establishing
the precise cause of the observed position change.
See the official [SimpleGoalChecker source](https://raw.githubusercontent.com/ros-navigation/navigation2/jazzy/nav2_controller/plugins/simple_goal_checker.cpp)
and [SimpleProgressChecker source](https://raw.githubusercontent.com/ros-navigation/navigation2/jazzy/nav2_controller/plugins/simple_progress_checker.cpp).

The next implementation snapshots/restores all four affected parameters,
requests `stateful=false`, uses an inner xy tolerance of
**`min(0.10 m, 0.4 × mission xy gate)`**, and sets the progress radius to that
inner tolerance. This asks Nav2 to keep checking xy while allowing small
corrections to count as progress. The existing **10-second** progress time
allowance, action wall deadlines, mission arrival/view gates and final home
tolerances remain unchanged. Policy regression checks were added; the new
build and relevant live smoke/full-route validation are **pending** in this
record. The earlier `b349...` measurements do not validate this new policy.

The prescribed build then passed at source `8383200e945f8b91af69c5afe04b0f788a6ae6bbad789c0cc851a20afced5e89`. Fresh scoped checks
reported **130 search tests**, zero errors/failures/skips, and **three detector
tests**, zero errors/failures with one existing skip. The three new C++ checks
cover inner tolerances, the observed drift/progress scale and malformed inputs.
The independent history collector also built with supplementary full source-time
base/optical transforms; its acceptance rules are unchanged. Actual smoke and
full-route results for this source remain pending. See
[navigation-inner-goal-build-20261201.json](data/navigation-inner-goal-build-20261201.json).

## Inner-goal live result: localization epoch failure

The actual `8383200...` two-stop run completed **11/16 views**, then failed
`epoch_invalidated_map_odom_discontinuity_before_observation` during its fourth
bounded localization recovery. Its slow second navigation eventually succeeded
after 91.088 wall seconds; the action was not still running when the proposed
GoalAngleCritic diagnostic checked its guard. **No parameter intervention was
applied.** Five views and home return remain uncompleted. The result reported
stopped motion and all three owned-cleanup checks passed. A separate parameter read verified
the four original navigation values and unchanged heading-critic threshold.
Actual duration was **284.054141 wall / 227.313 simulated seconds**.

The initial 90-second independent probe passed A4 but failed B3: one eligible
source at 37898.400 s preceded its earliest retained TF (37898.701 s). Its
predeclared warmup floor was 37898.369 s. This is an observed collector-startup
history gap, not proof that the production buffer fabricated a point. All 138
subsequent matched arrays had exact depth matches. A separately declared
45-second repeat used a 2.0-simulated-second warmup; it had zero matching
rejections but no qualifying moving source images, so **B3 still failed**.
Neither result is relabeled PASS. Supplementary full transforms in the first
capture measured camera z 0.24353 m and level optical up within floating-point
roundoff for those 138 sources only.

The exact transform pair behind the epoch rejection was not logged. The next
audit checks whether the raw map-to-odom translation metric depends on the
odometry origin; it does not establish that as this failure's cause. The
[retained summary](data/smoke-localization-epoch-failure-20261201.json) pins raw
mission, history and aborted-diagnostic evidence. The full retry did not start.

## Coordinate-invariant correction guard

The guard now applies both old/new map-to-odom transforms to the **same fresh
odometry-frame robot point**. Comparing transform translations alone depends
on the chosen odometry origin. The change retains the 0.5 m / 0.35 rad limits,
finite/fresh current-input watchdogs, bounded recovery and image-time-only
localization. All three guards use the same metric; future failures record
the old/new transforms and reference point/source timestamp. Four pure C++
regressions cover rotation about the robot, coordinate rebasing, genuine jumps
and malformed/overflow inputs. This fixes the coordinate dependence without
asserting that it caused smoke11.

The prescribed build passed at source `02d1e0fd847575a52a67c44b70fc65f7e8df1d12f1ada836c674cd1b37e546a6`; fresh checks reported
**134 search tests**, zero errors/failures/skips, and **three detector tests**,
zero errors/failures with one existing skip. The simulation was restarted
through the normal course launch and configured initial pose, without a truth
initializer. A fresh two-stop smoke is running; full scan/home acceptance is
pending. Each credited image now also retains full exact source-time camera
and base transforms for a later 3D execution-domain audit. Supplementary
metadata does not change the existing scan-credit gates. See
[epoch-reference-build-20261201.json](data/epoch-reference-build-20261201.json).
