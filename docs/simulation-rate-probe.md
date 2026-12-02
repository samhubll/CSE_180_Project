# Simulation-rate efficiency probe, 2026-12-02

A bounded nonmoving A–B–A probe met its preregistered **potential-only**
efficiency screen: the 1.25 target achieved RTF **1.00925**, compared with
**0.85907** before and **0.88880** after restoring target 1.0. The faster
target was **not adopted**. There was no search mission, motion-quality
validation, detection/latency measurement or full-mission savings estimate.

The closed run is `/tmp/cse180-validation/20261202-rate-efficiency-01`;
`run.exit` is 0. Its protocol declared 15-wall-second baseline, 30-second
candidate and 15-second restored cohorts with the existing detector,
sensors, rendering and bridges. Search-process snapshots at preparation
and run start were empty. No Navigator motion was commanded by this
probe. Native/odometry motion was not recorded, so this is not a measured
stationarity or stopped-motion acceptance check.

## Measured counters

RTF below is `(last simTime − first simTime) / (last realTime − first
realTime)` from actual `/world/warehouse/stats` messages. Protobuf integer
strings were parsed as integers before nanosecond subtraction. Cohort
endpoint spans are shorter than the requested topic-listening durations.

| Phase / target | Messages | Source sim time, s | Sim elapsed, s | Real-counter elapsed, s | Achieved RTF |
|---|---:|---|---:|---:|---:|
| A / 1.0 | 146 | 1028.052–1040.814 | 12.762 | 14.855530641 | 0.859073991 |
| B / 1.25 | 294 | 1043.007–1073.205 | 30.198 | 29.921213286 | 1.009250518 |
| A restored / 1.0 | 147 | 1075.341–1088.589 | 13.248 | 14.905538910 | 0.888797116 |

The candidate improved **17.4812%** over the initial baseline and
**13.5524%** over the restored baseline. The restored baseline differed
**+3.4599%** from the initial baseline. The declared screen required at
least 10% candidate improvement and restored baseline within 10%; both
conditions were met. This classifies observed nonmoving headroom only.

All 587 messages had a 0.003-second step, no paused flag, no backward
sim-time/real-time/iteration counters and no duplicate sim/real counters
within their respective cohorts. There are unobserved interphase gaps:
2.193 simulated /2.439491941 real-counter seconds, then 2.136 simulated
/2.600710223 real-counter seconds. The complete statistics endpoint
extent is 1028.052–1088.589 simulated seconds, over 64.722485001 real-counter
seconds; it is not a continuous three-phase sensor recording.

## Actual physics and restoration

Both setter acknowledgments contain `data: true`. Independent offline
decoding of all three saved raw world-state protobufs matches the recorded
JSON: desired RTF **1.0 → 1.25 → 1.0**, maximum step **0.003 s** and gravity
**[0,0,−9.8] m/s²** throughout. Query source times were 977.364, 1042.203 and
1074.570 simulated seconds. The first query predates the first statistics
sample; no continuous capture of that intervening period is claimed.
The world-state snapshot's reported-RTF scalar was zero in all three
responses; the actual rates above use the separate statistics counters.

This container has gz-sim **8.11.0**, gz-msgs **10.3.2** and gz-transport
**13.5.0**. In the [8.11.0 runner implementation](https://github.com/gazebosim/gz-sim/blob/gz-sim8_8.11.0/src/SimulationRunner.cc#L351),
a physics command reads gravity unconditionally. Omitting gravity from a
rate request can therefore zero it. The actual candidate and restoration
payloads explicitly included the unchanged captured gravity and step;
they did not change model/contact settings. The [UserCommands service](https://github.com/gazebosim/gz-sim/blob/gz-sim8_8.11.0/src/systems/user_commands/UserCommands.cc#L598)
is `/world/warehouse/set_physics`, `gz.msgs.Physics` →`gz.msgs.Boolean`.
Readback used actual world components through the [full-state service](https://github.com/gazebosim/gz-sim/blob/gz-sim8_8.11.0/src/systems/scene_broadcaster/SceneBroadcaster.cc#L595),
not the source-world SDF or an acknowledgment alone.

## Limits and reproduction

This is one short crossover, with unequal phase durations and no CPU
utilization trace. Concurrent offline analysis may have changed CPU load;
that confound and time-varying rendering/inference load are not excluded.
No faster-profile reliability or causal speedup is established.

Unchanged integration step and gravity do not preserve wall-clock control
sampling relative to simulated motion. For example, the [Jazzy timed behavior](https://github.com/ros-navigation/navigation2/blob/1.3.12/nav2_behaviors/include/nav2_behaviors/timed_behavior.hpp#L218)
uses `rclcpp::WallRate`. Search's supervisor also has a wall timer, whereas
the detector's simulated-time timer demands more inferences per wall second
as achieved RTF rises. A candidate needs separate actual tight/ordinary
16-view and home execution, native/source-time diagnostics, detector rate
and latency, depth/TF availability, scan checks and stopped cleanup before
any adoption. Existing tolerances, ages, source matching, timeouts and
acceptance criteria remain unchanged. The current target remains **1.0**.

The [evidence JSON](data/simulation-rate-probe-20261202.json) pins all raw
run files, the preregistered protocol/driver, request payloads, snapshots,
analysis helper, installed API headers and source/binary/build evidence.
It embeds the exact offline helper for reproduction without rerunning or
changing Gazebo:

```bash
ruby -rjson -e 'print JSON.parse(File.read(ARGV.fetch(0))).fetch("reproduction").fetch("analysis_helper_source")' \
  docs/data/simulation-rate-probe-20261202.json > /tmp/cse180-rate-reproduce.rb
ruby /tmp/cse180-rate-reproduce.rb \
  /tmp/cse180-validation/20261202-rate-efficiency-01 > /tmp/cse180-rate-reproduced.json
```

The read-only snapshot helper's isolated build and eight synthetic checks
passed before this run. This run supplies actual component-format readback;
it does not exercise motion or validate the rate setting for a mission.
