# Stationary likelihood-model diagnostic: all declared checks pass

This **private stationary experiment** passed its eight prospective sensor
criteria and separate held-out Native guard. It ran on parent source
`6bafff53f278b0b4c5132988ef2f34fc0e0870881da8cfef2bd13b923804ea76`,
using an inherited particle filter. Only the runtime laser model changed
`likelihood_field` (LF)→`likelihood_field_prob` (LFP)→**restored LF**.
Alpha4 remained.001, beam skipping remained false, and full readbacks proved
all other AMCL parameters identical. This does not prove a fresh-start,
turning, transit, person-localization or full-mission result.
The [measurements and pinned evidence](data/amcl-likelihood-scoring-diagnostic-20261202.json)
refer to `/tmp/cse180-stationary-lfp-diagnostic-20261202/run-01`.
The earlier R20 smoke remains failed0/16 with no verified home return. The
private alpha4 reference retains its failed mean-to-LF-peak criterion; neither
failure is waived by this experiment.

## Protocol fixed before testing

The launcher held the simulator mission lock and checked exact owned process
tokens. It sent **no motion goal**, velocity, initial pose, PF reset or truth
input. Nav2 source inspection shows changing `laser_model_type` recreates
laser/message filters; its separate PF-reset branch is not enabled.
The existing C++ gate observed fresh sensors and requested legitimate AMCL
no-motion updates. Each request pair followed≥3 simulated seconds of actual
odometry at≤.01 m/s/≤.02 rad/s; sensor ages≤.5 s, local costmap≤1 s and gaps≤.3 s
were unchanged. Valid future odometry within100 ms was counted/skipped before
accepted source/stop endpoints; it earned no future stop credit.
After a baseline pair, LFP was set/read back, followed by three stationary
request-pair windows and a final≥10 simulated-second stopped tail. Six ACKs
were not accepted as six updates: raw AMCL scan-source headers had to prove
at least six distinct post-switch filter updates. The normal path and signal
trap restored LF with a full readback before capture cleanup.
Raw sensor/state topics plus particle clouds, NativeV2 and CameraV5 were
armed before the sequence; captures had fixed180 wall-second durations.
All project/helper nodes used simulated time. Driver/captures exited0;
all capture PIDs were absent and no writable bag descriptors remained before
read-only SQLite analysis. Native was excluded until sensor choices and
criterion results were sealed.

## Actual results against every prospective criterion

| Sensor criterion | Required | Actual | Result |
| --- | --- | --- | --- |
| All post-phase R8 medians | ≤.20 m | maximum.030000 m | PASS |
| All post-phase R8 P90 | ≤.50 m | maximum.042426 m | PASS |
| Every post-phase R8 support | ≥40 | minimum160 | PASS |
| Final mean to same-scan sampled LFP peak, xy | ≤.10 m | .025000 m | PASS |
| Final mean to peak, yaw | ≤.05 rad | 0 rad | PASS |
| Cloud within.10 m/.05 rad of peak | ≥1% | 99.95% | PASS |
| Actual distinct post-switch AMCL sources | ≥6 | 6 | PASS |
| Stop/freshness gates and exact model restoration | all pass | all five gates/readbacks pass | PASS |

R8 replay used81 actual post-window/tail scans:21/20/20 from the three request
windows and20 from the final tail. The baseline's20 scans had median0/P90.03 m;
post-window medians were0–.03,.03,.03 m; the final tail was.03/.03 m with172
supporting hits. Replay used recorded scan-time TF and the production C++
distance field. It introduced no latest-TF localization or Native-selected rays.
All raw odometry in the five analyzed windows had exactly zero measured linear
and angular speeds, with no gaps>.3 s. The final analyzed stopped span was
17.424 simulated seconds, including the separate10-second tail. No action
worker started. The bag contained zero `/cmd_vel` samples; silence is not
proof of zero commands, so the physical stop claim comes from odometry.
The held-out guard required final actual AMCL xy error≤.25 m. After sealing,
Native scoring gave:

| Selected update | AMCL xy error m | Unique poses /particles |
| --- | --- | --- |
| Baseline LF | .157757 | 176 /501 |
| LFP after first pair | .033741 | 12 /996 |
| LFP after second pair | .036672 | 11 /2000 |
| LFP after third pair | .038094 | 11 /2000 |

The final signed yaw error was+.005608 rad; the held-out xy guard passed.
These are four selected updates, not a mission-wide accuracy bound. Weights
were uniform after resampling; duplication and small covariance do not prove
independent information or general reliability. Repeated stationary scans are
correlated and the inherited filter differs from a fresh startup.
Cloud processing headers lagged AMCL scan headers by69/54/84/**102 ms**.
A borrowed100 ms offline assertion was corrected before results/seals/Native;
no runtime or prospective threshold changed. Exact AMCL-source/scan joins and
unique equal bag receipts establish chronology, not common acquisition headers
or callback-ID proof. Snapshots were not retimed to the tail end. A frozen
legacy label says three events; actual records/results contain four unchanged.

All332 saved PPMs passed exact array/image headers, layout, length and SHA256;
all were empty, with zero boxes or reported capture drops. This experiment
therefore supplied no positive person-recognition or marker-confirmation proof.

## Subsequent candidate and remaining validation

After this evidence, a separate candidate changed one production YAML model
setting to LFP, retaining alpha4=.001 and all source-time/person/view/home gates.
Its source identity is
`8a1913b4b46b1b5edb0a5bb81ed3b430b94ef8dae548827bc03b912ac67ba4d1`.
The prescribed automated build/check command exited0:217 search checks passed;
detector checks reported3 tests,0 failures/errors and1 existing explicit skip.
All six command codes were0 with stable source identity; overall acceptance
remained incomplete. Fresh candidate qualification and required full missions
remain separate from this build and parent6b stationary experiment.
