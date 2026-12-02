# First F5 clock-stall test: FAILED, 2026-12-02

The required F5 case **remains FAILED**. Search detected the clock stall,
cancelled its active navigation and stopped safely, but the required ordinary
restart failed with `readiness_timeout_map`. Successful stop handling does not
override failed recovery or turn this required case into a diagnostic.

Actual case: `/tmp/cse180-validation/20261202-fault-battery-01/F5`.
Production source identity:
`76fb8a60eaafa19c03fd2fb7bff5104fc38df25e32f666713f16833b68ef6c92`.
The [evidence JSON](data/fault-F5-first-validation-20261202.json) pins the
predeclared manifest, injection acknowledgments, independent raw observer,
stopped proof, failed recovery and a sealed launch-log prefix.

## Observed handling and failed recovery

The runner observed a newly executing navigate before requesting Gazebo pause.
Pause/unpause both returned `data: true`. The declared hold was six wall
seconds; measured acknowledgment-to-unpause-command time was **6.314892237 s**.
The independent observer measured a **7.605196998-wall-second clock gap** with
only **0.006 simulated seconds** advancement. These values describe different
intervals; the six-second parameter is not the observed clock-gap duration.

| Observation | Actual result |
|---|---|
| Tested mission | Failed, `simulation_clock_stalled`, exit 1 |
| Mission wall /simulated duration | 16.050811859 /3.975 s |
| Views | 0/8; no home-navigation success |
| Selected navigate | `dc2d8eea207b988ae14c6d1d5b2a7e0d`, EXECUTING →CANCELING →CANCELED |
| Independent primary stop/action observer | `PASS`, exit 0, matching failed mission identity |
| Primary continuous stopped odometry | 9.792 simulated s after result |
| Separate post-result zero proof | 6.084 simulated s; raw guard action status remains `UNVERIFIED` |
| Mission cleanup | Cancel acknowledgments, worker reaping and parameter restoration all true |
| Ordinary recovery | Failed, `readiness_timeout_map`, exit 1, 0/8 views, no home recorded |
| Recovery wall duration | 92.052363454 s |
| Candidate assessment | Exit 1, `INCOMPLETE_OR_CONTRADICTED`; ordinary recovery check false |

The primary raw observer contains 273 post-result odometry samples, with
maximum linear/angular speeds both zero, maximum source gap 0.036 s and maximum
arrival age 0.018 simulated s. Final receipt age was 0.032825286 wall s. It
recorded a zero command within 250 ms of the result, no later nonzero/invalid
commands, no unclosed observed executing goal and no dropped samples. The
guard's overall `UNVERIFIED` status is not relabeled as an action PASS.
The worker's intermediate action file still says `running`; actual terminal
evidence comes from independent Nav2 status observations and parent cleanup.

## Launch-log sequence and scope

The still-active world's log was copied **only through the complete line
reporting container PID856186 exit −6**, then that immutable prefix was hashed:
`/tmp/cse180-F5-first-evidence-20261202/warehouse-launch-through-container856186-exit.log`.
It contains **1504 lines /182355 bytes**, SHA-256
`38fce2b8c326cb5cbea9b4ed5ef8e0037bb721cbbf4b9870fbd6225676a7b52f`.
Later world-log appends cannot change this evidence. The seal metadata records
the original path and exact last line; no hash of a mutable tail is claimed.

The prefix records the following ordered sequence:

1. Navigation lifecycle manager reports no collision-monitor heartbeat and
   “4000 ms” timeout, then shuts down related nodes (lines1334–1335).
2. Managed nodes reset, followed by component reconfiguration (line1400 onward).
3. After docking-server configuration messages, the log prints a Magick
   SIGSEGV/signal11 diagnostic (line1503).
4. Launch reports the composed `nav2_container`, PID856186, died with exit−6
   (line1504). Map server and AMCL had been loaded into this same container.

The crash lines have no independent timestamp; their ordering is observed.
This sequence does **not establish the root cause of the segmentation fault**.
The later map-server query returned `Node not found`; the saved ROS node list
also lacks the lost map/AMCL/Nav2 components. The ordinary recovery's missing
map and lack of home/action credit are retained as failure evidence.

## Proposed next retest, not yet verified

The proposed change is a **15-second lifecycle-manager bond timeout**, while
preserving Search's **three-wall-second clock watchdog**. The installed
composed Nav2 launch constructs its lifecycle managers with autostart/node-name
parameters, without the ordinary configured parameter file. Merely adding a
manager value to that YAML therefore does not establish that it reached those
nodes; the proposed wrapper uses launch-scoped `SetParametersFromFile`.

This proposal is **untested here** and is not claimed to fix the underlying
crash. A new source/config identity, fresh normal launch, actual effective
manager/time parameters and a newly predeclared F5 run must demonstrate the
clock watchdog, independent cancellation/stopping, restored clock, ordinary
scan/home recovery and complete cleanup. Preserve this first failure unchanged.
No ROS/Gazebo calls, build, Git operation or production edits were performed
to prepare this documentation.
