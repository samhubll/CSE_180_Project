# LFP and course-alpha4 short qualification: two passes, 2026-12-03

Source `a956b5b7…` passed both declared two-stop, 16-view, return-home short
qualifications. Every credited image passed the unchanged independent Native
limits of **0.25 m XY and 0.10 rad yaw**. These are two accepted short runs;
positive-person, E7, full-route and complete-coverage acceptance remain unproved.

The candidate changed only alpha4 from 0.001 to the course value **0.2**, plus
YAML comments, while keeping `likelihood_field_prob`, 20 m laser range,
alpha3 0.02, `do_beamskip=false` and BT acknowledgement timeout 200 ms. C++
control, source-image TF, 20 ms depth matching, detector, physical geometry,
view/home gates and accuracy limits stayed unchanged. This tests the broader
rotation-induced proposal hypothesis discussed in the preceding
[one-pass/one-failure LFP result](amcl-lfp-repeated-short-validation-20261202.md).
That earlier failure and the private LF/alpha4 diagnostic's failed criterion
remain failures.

The first run used a fresh owned course Gazebo warehouse, normal physics and
one normal startup prior. Search and recorders restarted for run 2, which
inherited the continuing world and particle filter. These are sequential
repetitions, not independent fresh-filter trials or an isolated parameter A/B
test. The default scene had no private fixture during either run. All movement
was simulated, simulation-facing nodes used simulated time, and Native poses
were used only for independent offline scoring.

| Observed measurement | Trial 1 | Trial 2 |
|---|---:|---:|
| Internal mission / independent short result | 16/16, **PASS** | 16/16, **PASS** |
| Duration wall / simulated seconds | 442.756 / 420.621 | 451.655 / 423.945 |
| Distinct credited image sources | 59 | 56 |
| Maximum credited Native XY error | **0.058115 m** | **0.064229 m** |
| Maximum credited Native yaw error | 0.003237 rad | 0.003375 rad |
| Recorded map-home XY / yaw error | 0.059451 m / 0.034554 rad | 0.062438 m / 0.046785 rad |
| Terminal Native displacement from that run's actual start | 0.099358 m | 0.051278 m |
| CameraV5 saved images | 875, all empty | 884, all empty |
| Exact C++ scan-metric containers / sources | 170 / 85 | 172 / 86 |
| Actual particle-cloud messages | 881 | 874 |

Both runs reported stopped cleanup and actual return-action success. All six
runtime exit receipts were zero per run; the repeat driver and restoration
monitor also exited zero. Before either SQLite read, independent guards checked
all four capture PID/start tokens absent and no writable canonical database
descriptors. No missing or interrupted receipt was replaced with success.
All seven controller parameter restorations passed independent actual readback.

Every PPM's bytes, SHA-256 and original image/detection headers were verified.
Each of the 115 credited sources had its exact saved image and independently
reconstructed raw image-time TF. All logged C++ scan metrics replayed exactly;
all 85/86 local-range sources were healthy, with minimum support 93/115.
Full-range residual diagnostics remained separate from the local health gate.
These checks do not assert continuous Native accuracy at every motion instant.

HistoryV2 completed actual 180-wall-second cohorts, accepting 332/321 distinct
sources with exact CameraV5 overlaps, requested image-time TF and depth within
20 ms. Each retained one `depth_match_missing` rejection. Their received-source
contracts passed; actual `all_inputs_available=false`, full-B3 acceptance=false,
positive-box witness=false and production no-fake-point proof=false remain
reported. No positive box existed to exercise localization in these runs.

Mission-source camera cohorts had 841/848 images at approximately 2.000
simulated Hz and 1.912/1.894 wall-arrival Hz. Image-age median/P95/max was
0.270/0.300/0.687 and 0.282/0.315/0.390 simulated seconds. Search's eligible
observation lists contained 664/657 images; return-phase observation freezing
means those lists are not the full detector stream. Their individual rates and
ages are retained in the data packet. These are end-to-end image ages, not
isolated inference-duration measurements.

Actual detector readback was CPU YOLOv8n, one CPU thread, 320×240 source RGB,
inference size 640, confidence threshold 0.5 and maximum rate 2 Hz. No threshold
comparison was performed. All **1,759 saved arrays were empty**, with zero
boxes, zero positive confidence samples and no reported camera drops. These
runs provide no recognition-range, positive-person localization or confirmed
person-marker measurement.

The new ten-topic recording retains the original nine channels and adds actual
`nav2_msgs/msg/ParticleCloud`. All 1,755 cloud payloads passed bounded CDR,
finite-pose/weight and unit-quaternion checks; populations ranged from 501 to
2,000. Fixed view-event quantiles 0/8/15 selected three snapshots per run.
Their particle counts / exact unique poses were 2000/486, 501/150, 2000/561 and
2000/612, 501/145, 501/294. This is an inventory, not a new acceptance gate or a
measurement of occupancy near an independently evaluated likelihood peak.

Each selected AMCL/cloud pair had a unique equal bag-receipt timestamp. That
is processing chronology, not callback-ID or acquisition-time proof. Cloud
headers use Nav2's processing `node.now`; their observed offsets from the AMCL
scan source were 69/63/81 ms and 75/69/72 ms, without an invented offset limit.
Uniform post-resampling weights were not treated as raw sensor likelihoods.

The prescribed build and automated checks passed: 217 Search tests, three
detector tests with one explicit skip, and all six command exit codes zero.
The build's overall acceptance result remained **INCOMPLETE**. Both short
passes allow the next bounded validation step; they do not establish full
missions, all required fault handling, positive perception, E7, report or package
acceptance, or statistical robustness of the new localization setting.

[The concise data packet](data/amcl-lfp-proposal-repeated-short-validation-20261203.json)
contains actual flags, timestamps, profile/readback evidence and artifact hashes.
Closed audit commands were `bash /tmp/cse180-amcl-lfp-proposal-mission-01-trial-{01,02}-offline/run-audit-after-closed.sh`
and the corresponding `run-cloud-audit.sh`. Root executed the owned repetitions
under `/tmp/cse180-validation/20261202-amcl-lfp-proposal-mission-01`; a rerun needs
a fresh owned directory and review, not reuse of these frozen paths. Raw bags,
PPMs and generated analysis remain outside Git. Canonical observer/decoder
sources are tracked in `docs/validation-tools`; the private absolute audit
adapters are not claimed portable from a Git checkout alone.
