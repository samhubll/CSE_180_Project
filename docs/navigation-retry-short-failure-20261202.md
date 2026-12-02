# Candidate55 completed its first short mission but failed qualification

Source`55edf217…` completed16/16 views and its recorded map-home return in
**605.656 wall /542.271 simulated seconds**. It nevertheless failed the
predeclared qualification: CameraV4 exited1 with a missing exact RGB source, and
the independent credited-image native XY error reached **0.548607m**, above0.25m.
The repeat runner stopped with exit125; **trial2 never started**. The planned
private f006 long-view variant was not executed or substituted for this result.
[The JSON record](data/navigation-retry-short-failure-20261202.json) pins48 actual
input/output/source artifacts and retains both failures.

The prescribed build/automated checks passed217 search cases and3 detector cases
with one existing skip. The fresh course world used simulated time, normal
physics, the unchanged calibrated drive and normal one-shot localization prior.
Actual BT default_server_timeout was200ms. All five Navigate actions succeeded,
and every logged goal policy had`navigation_retry:false`; the tight internal
first-approach tolerance stayed0.02m. Two corrective Navigate actions were needed
at stop2. This run did not exercise the new failed-Navigate0.04m retry branch.

## Recorded gates and physical accuracy are different

All16 views independently met their actual map XY/yaw, speed, settling/dwell,
distinct-image and finite image-time TF requirements. All57 credited source
stamps joined saved real PPMs. These checks did not establish map accuracy:

| Independent observation | Measured result |
| --- | ---: |
| Credited map/native XY median /P95 /maximum |0.454178 /0.547872 /0.548607m |
| Credited map/native yaw maximum |0.013507rad |
| All1,012 recorded AMCL means: maximum XY error |0.611322m |
| Logged scan-source sample: maximum XY error |0.611488m |
| Terminal source-time map/native XY discrepancy |0.552976m |
| Actual native return displacement /yaw from initial native pose |0.355368m /0.018089rad |
| Controller-reported map return XY /yaw |0.051258m /0.044824rad |

At recorded home, the reconstructed map pose was approximately
`(2.197434,-21.143419)`, while native position was`(2.120000,-21.299980)`:
0.174663m initial discrepancy. Native data is independent scoring only; it never
initialized/repaired localization or selected goals. These errors remain adverse
evidence even though every short-route action and map gate completed.

The unchanged production C++ scan metric replay matched **220 logged metric
containers at110 source stamps**, with zero mismatches and no local-domain
rejections in that sample. Passing the8m scan/map-health check does not prove
physical localization accuracy. A separate causal comparison of direct AMCL,
source-time TF and incremental odometry is still needed; this record does not
attribute the drift to one parameter merely from the observed error.

## Camera failure remains a failure

The recorder saved1,123 real PPMs, all empty arrays, and verified their source
headers and bytes/hashes. One additional post-warmup source could not match exact
RGB history: **81.900sim seconds**, after the declared68.434s warmup cutoff but
before the mission began at87.696s. No budget, future-RGB or cache-capacity error
was recorded. Its delivery cause is unestablished. It is not retrospectively
relabeled as warmup, and the original`partial_inputs`/exit1 remains unchanged.
There is no missing credited PPM, but that does not turn the complete recording
into PASS under the original protocol.

The exact mission interval contains1,085 recorded arrays at1.999996 simulated Hz.
Their arrival age median/P95/maximum is0.303/0.354/0.474sim seconds. Search logged
876 distinct processed sources at2.000005 simulated Hz, with corresponding ages
0.327/0.399/**4.518**s. The longer Search delay remains recorded; it must not be
replaced by the camera recorder's smaller latency. These are end-to-end arrival
ages, not isolated NN compute time. Search's observation records stop after its
delayed-observation drain before home navigation, so their source-span rate does
not claim continuous observation throughout return.

The independent180wall source-safety cohort accepted312 sources and reported no
rejections after its separate startup exclusion. It retained
`all_inputs_available:false`, `b3_acceptance_gate_pass_claimed:false`,
`positive_box_header_witness_observed:false` and
`production_no_fake_points_verified:false`. Its true scoped source-contract flag
is not a substitute for those false/full-gate flags. No positive ROI, person
localization, recognition range or person accuracy was measured in this run.

## Cleanup and retained evidence

Recorder/native/history captures exited0; CameraV4 exited1. The worker was reaped,
cancellation cleanup completed, the robot stopped according to the mission, and
an independent actual parameter dump confirmed all seven temporary Nav2 values
restored. The restoration monitor's mission/dump hashes match the actual files.
The raw database was opened only after all final markers, retired recording PIDs
and no canonical write descriptors. Both closed scan replay and full native/PPM/
late-home audits exited0; those analysis exits do not certify the failed trial.

Actual raw inputs are under
`/tmp/cse180-validation/20261202-navigation-retry-mission-01/trial-01`.
Closed outputs are under
`/tmp/cse180-navigation-retry-mission-01-trial-01-offline`.
The prepared trial2 audit explicitly refused to open a bag after the repeat
runner ended before trial2 began. No second dataset or reliability result exists.

The next work is a source-time causal localization breakdown and separate
collector-transport investigation, then a fresh qualification if corrected.
Neither thresholds nor required checks are waived. Two qualified short runs,
actual E7 fixture views, full default/added-person missions, report, final ZIP
and complete acceptance remain unverified.
