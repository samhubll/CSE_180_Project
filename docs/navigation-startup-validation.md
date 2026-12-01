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
map-frame navigation for home-yaw corrections. These settings require a new
live smoke and full-route validation before any acceptance claim.
