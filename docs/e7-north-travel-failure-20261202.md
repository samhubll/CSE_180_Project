# Northern E7 traversal failed before its first view

The private northern diagnostic failed **0/8 views**, with no verified return
home. It therefore supplies no 20-image stationary recognition/depth cohort and
no E7 PASS. The actual navigation failure, earlier setup failures and successful
post-failure stop are retained separately in
[the evidence JSON](data/e7-north-travel-failure-20261202.json).

This is frozen diagnostic variant `1e4e4391…`, derived from production
`7132444e…` before the later retry-policy correction. The original source inputs
are preserved under `/tmp/cse180-before-north-retry-fix-20261202`; they are not
replaced by a later checkout. The ordinary course world used simulated time,
normal physics and the calibrated drive. The exact, independently owned female
fixture had native ID 219 at `(-7.045,21.095,0)`, yaw 177.5°. That validation-only
placement never selected or altered a production goal. The existing global
stop 38/index 37 was `(-3.35,24.55)`, with the unchanged required 0.05m XY gate.

## Actual arrival evidence

The run lasted **385.251 wall / 330.546 simulated seconds**. Both Navigate goals
were accepted; no stop or view was silently credited after their failure.
Closed recording reconstruction paired 9,182 source odometry samples with
map/odom TF and independent native poses, using real source brackets rather
than latest/extrapolated localization.

| Observed Navigate result | Attempt 1 | Attempt 2 |
| --- | ---: | ---: |
| Result / wall seconds | Timeout / 240.072 | Aborted / 139.811 |
| Minimum reconstructed map XY target error, m |0.141622 |0.011933 |
| Longest sampled stopped window inside outer 0.05 m, s |0 |4.068 |
| Longest sampled stopped window inside internal 0.02 m, s |0 |0.144 |

The strict stopped condition used here is the existing plugin's 0.01 m/s and
0.02 rad/s. During the second attempt's **2924.100–2928.168sim-second** window,
114 actual samples had maximum 36 ms source gaps, XY error 0.032663–0.037688m,
maximum speed 0.007672 m/s and yaw rate 0.018436 rad/s. A separate 3.960 s window also
met the outer gate while remaining outside the internal 0.02 m gate. This supports
reviewing the internal arrival policy; it does not directly observe Nav2's
private goal-checker timer or callback/buffer timing. The required outer 0.05 m
acceptance limit was not changed by this analysis.

The final server log separately records a **compute_path_to_pose goal-request
acknowledgment timeout**, followed by FollowPath cancellation and Navigate abort.
The actual BT default server timeout was 20 ms. That is an observed failure;
no API latency measurement proves why the acknowledgment was late, and the
inner-goal evidence does not prove it caused that timeout. No route change is
justified merely by equating either event with physical unreachability.

![Actual source-pose navigation diagnostic](assets/e7-north-navigation-failure-20261202.png)

Native poses are scoring only. Maximum paired map/native XY errors were 0.271651 m
and 0.330211 m. The final source reconstruction was 0.014831 m from the nominal goal
in map, while native position was approximately`(-3.470676,24.396354)`.
These observations preserve localization discrepancy; they do not repair the
production estimate or certify person accuracy.

## Capture and stopped cleanup

CameraV4 saved 671 distinct, **all-empty** actual arrays/PPMs. Every saved RGB and
array/header joined the closed raw recording exactly. The exact mission interval
contains 661 processed images at 2.000 simulated Hz, with array arrival age median
0.315s, P95 0.402 s and maximum0.561s. These are end-to-end simulated arrival ages,
not isolated NN inference latency. There were no real NN boxes, positive ROI
checks or localizations. Unqualified travel images do not establish that the
fixture was visible or missed by recognition.

All 14 raw topics have nonzero messages. The canonical recording has three
FILE-zstd parts totaling 872,000,955 compressed bytes. Conversion operated only
on a new hash-verified copy; original compressed files stayed unchanged. The
raw recorder outlasted the failed mission, so its additional tail is not mission
view credit or a basis for dividing raw counts by mission duration.

Recorder, native, camera and independent odometry captures all exited 0, owned
survivors were 0, all seven controller parameters were independently restored,
and the worker/cancellation cleanup completed. An independent check found 215
valid post-terminal odometry samples at 2970.216–2977.920sim seconds, a 7.704 s
span with maximum 36 ms gaps and **every actual XY/yaw twist 0**.

The original aggregate's stopped check remains false: its assessor looked for
`source_identity`, while the real collector records `source_context_identity`.
The separate stopped witness checks the actual key, finite/unit poses, strict
source ordering, freshness after terminal, all error counters and actual twists.
It does not overwrite that failed aggregate or turn the failed mission into a
success. No home return was verified.

Two preceding attempts also remain recorded. Attempt 01 waited for Search-only
mission/marker topics before starting their publisher and exited 1 with 0 survivors;
no Search or motion started. Attempt 02 exited 127 before recording/motion because
its captured PATH referenced a removed VSCode ripgrep location. The existing
utility was restored to a stable installed path before attempt 03. Neither setup
failure is a detector, range or warehouse-coverage observation.

The closed analysis exited 0. Reproduce it with a NEW output directory:

```bash
bash /tmp/cse180-e7-closed-analysis-20261202/run-closed.sh \
 /tmp/cse180-validation/20261202-e7-north-stop38-03 /tmp/NEW_CLOSED_OUTPUT
ruby /tmp/cse180-e7-north03-stop-witness-20261202.rb
```

The JSON pins 46 input/output/source artifacts, including the old source snapshot,
actual BT parameters, fixed server-log prefix, source-window diagnosis and
independent stop witness. The next task is a focused, separately verified
arrival/acknowledgment correction followed by a fresh diagnostic. Full default
and added-person searches, real stationary fixture views and E7 remain pending.
