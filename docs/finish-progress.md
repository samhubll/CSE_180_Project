# Finish progress

This tracker records observed completion, not code presence. Update it after
each integration result or completed acceptance group. Keep historical failed
runs and use a new evidence path for each attempt.

## Current roadmap

```text
[done] Sensor contract and source-time C++ perception
[done] Detector measurements and initial warehouse coverage plan
[implemented; parent qualified] Mission and short scan/home runs
[parent passed; current-source repeat pending] Basic fault runs
   |
   +--> YOU ARE HERE: current-source fault batch; two positive short qualifiers passed
   |
[retry pending] Full default mission: 74 stops / 592 views, scoring and home
[todo] Remaining positive-input and localization-epoch fault cases
[todo] Obstacle response and close-person merge diagnostic
[todo] Resolve or justify remaining coverage gaps
[todo] Full added-person mission with a second legitimate starting pose
[done on current 9df] Actual RViz markers and Gazebo-motion observation
[todo] Actual <=2-page report, rendering and visual inspection
[todo] Whole six-package workspace ZIP, extraction and fresh build
[todo] Final conjunctive 34-gate acceptance test
```

The basic batch exited0 and all four per-case sequential guards passed. Closed review now supports F5 and F7; covariance alone does not
complete the positive localization-epoch case. Parent a956 recorded9/34 PASS with25 required gates not passed. The new
[10m depth candidate](localization-depth-limit-candidate-20261203.md) needs
current-source runtime revalidation. No full mission is complete. The current
planning allowance is12–24 additional active hours, subject to observed failures;
it is not a finish-time guarantee. Commit and push each completed evidence/code
unit, preserving failures and keeping raw logs out of Git.

| Work | Current observed state |
| --- | --- |
| Build and scoped checks | Current candidate `9df914ef` (`b07e910`) applies the 10 m localization-depth default. The prescribed build and scoped checks passed 218 Search tests and 3 detector tests with one existing skip. Both current-source16-view/home qualifiers passed independent source/native/person checks. Current fault batch is running; full missions remain pending. [Receipt](localization-depth-limit-candidate-20261203.md). |
| Perception | Source-time C++ implementation retained. Historical parent-a956 frontal fixtures produced finite localizations and a visible stable-ID marker. The first parent full attempt exposed background-depth extras. Current 9df two short runs independently passed:96/128admissions, standing-person errors0.149326/0.236689m and0extras. Both exact source/depth10/image-timeTF admissions were corroborated. [Measured record](depth10-live-validation-20261203.md). |
| Transit, scan, return integration | Historical parent a956 passed both closed16-view/home short qualifications: credited Native xy maxima0.058115/0.064229m, all captures/source guards/stopped cleanup/actual7restore passed. [Measured record](amcl-lfp-proposal-repeated-short-validation-20261203.md). These sequential shorts prove no positive person, full route or complete coverage; earlier failures remain historical. |
| Full default search | **0 completed**; [first attempt](full-attempt01-background-depth-20261203.md) cancelled47/592 after two confirmed background-depth extras. Clean stopped/cancelled capture retained; bounded-depth fix and fresh full run pending. |
| Combined unknown-person/second-home search | **0 completed**; declared five-person full run pending. |
| Controlled fault scenarios | Historical parent a956 [four-case batch](basic-faults-a956-validation-20261203.md) passed closed review: F5 and both F7 methods, each with8-view/home recovery and actual seven-parameter readbacks. Covariance failed safely after one pre-injection view; positive epochF6 and other fault groups remain unverified. |
| Obstacle and close-pair scenarios | Required observed checks pending. |
| Coverage | Current74-stop geometry retains3496 nominal misses/3.1464m² and unresolved continuous/3D/recognition scope. The [gap audit](coverage-gap-audit-20261203.md) conditionally accounts for the nominal cells without changing that denominator. Both Stop38 and the private northwest test missed the northern fixture. Neither the75-stop northwest nor84-stop proposal is adopted. |
| Final PDF | Required actual full-mission table and final rendered PDF pending. |
| Whole-workspace ZIP | Six-package UNFINISHED checkpoint ZIP verified; separate extracted build passed all6 packages in21m32s atd7a069b7. Final PDF/submission G3 remain pending. |
| Final acceptance | Parent a956 recorded 9/34 PASS and 25 not passed; that matrix is historical after the depth-limit behavior change. Current 9df live and final conjunctive acceptance remain pending. Current build/resource, live contract, bounded-motion, marker and observed-GUI evidence support 11/34 PASS; 23 required gates are not passed. Evaluate-only exited1/INCOMPLETE; the final fresh suite is pending. [Receipt](depth10-build-receipts-20261203.md). |

The historical **AMCL8 candidate** passed one short mission, following retained failures;
the subsequent tight-stop failure means repeatability is not established.
It changes AMCL's measurement domain and random-likelihood normalization.
The fresh-start comparison does not establish causality or person accuracy.
Person confidence, localization rules, view gates and home tolerances remain
required. See [the observed result](amcl-local-range-live-validation-20261202.md).

The earlier **12–18 hour** estimate is not a reliable countdown. The requestedone-hourcheckpoint is documented in
[the closeout](hour-closeout.md); it is not final project completion. Repeated observed integration failures
have widened the earlier estimates; this is not a countdown.
The controlled faults and full-route results may reveal further work. The two
full routes dominate: each has 592 required views and at least 1480 simulated
seconds of settling/dwell, before travel, turns and retries. Estimated full-run
time is a planning allowance, not a measured mission result. Update the estimate
after the first actual full route. The historical713 short runs took approximately8 minutes
each, including transit and home return; later candidates failed qualification. Extrapolation to74 stops is uncertain:
allow several hours per full mission, followed by scoring and a fresh extracted
workspace build. Fault and E7 checks come first and can reveal required fixes.

The current candidate separately fixes the observed zero-covariance startup
prior and the independently scan-measured yaw odometry scale. The nonzero prior
alone completed a short mission but failed its native accuracy guard; that
adverse result is retained. See the [startup trial](amcl-startup-prior-live-validation.md),
[drive derivation](drive-calibration-review.md), and
[independent live calibration](drive-calibration-live-validation.md).

To reduce repeated long runs, the already-declared combined scenario shares
one full mission across added-person and second-home checks. Independent
preparation runs in parallel; robot motion has one owner. Completed units are
committed and pushed to `origin/main`.

The bounded [two-Spin diagnostic](amcl-rotation-diagnostic-20261202.md)
completed with all captures closed and actual stopped tails. R8 median improved
from0.21 to0.18m; selected independent AMCL position errors improved from0.169
to0.139m. The stronger sensor mode remained outside actual particle support.
All earlier failed prearms are preserved. A separately declared course-default
alpha4 comparison failed its mean-to-likelihood-peak criterion:0.177m exceeded
0.10m. Particle support and scan residuals improved, but independent position
error worsened from0.135 to0.156m. The original setting was restored. The new
stationary likelihood-scoring comparison passed8/8 sensor checks and its
independent pose guard (0.158→0.038m). Candidate8a1913b4 changes only the
likelihood model and passed fresh automated checks. Both fresh-world short
missions completed16/home, but trial2 failed independent credited-image
accuracy (0.330539m >0.25m); only trial1 qualified. No full-mission acceptance
follows, and all earlier failures remain recorded.

Candidatea956b5b7 changed only alpha4 to the
course default0.2 alongside LFP. New captures add particle clouds. The failed
8a second run and earlier failed alpha4/LF experiment are retained; no gate
is relaxed. Its subsequent two short qualifications passed; no full mission
is certified by the build or those short runs.

Both a956 short runs are now independently qualified. Their sequential/inherited
filter scope is explicit; all1759 saved arrays were empty. The northern
source-collision-eligible female fixture was newly inserted and verified in
Gazebo after closure; the first controlled Stop38 run completed8views/home but its wrapper failed124
from a terminal-recorder race. Northern160credited arrays had0boxes;9later
return detections were default-standing and were fenced from Search.
[Closed evidence](e7-north-stop38-visibility-20261203.md) supports shelf
occlusion rather than range/FOV/depth shortage. The preexisting geometry
proposal northwest point completed its private
[predeclared diagnostic](northwest-viewpoint-protocol-20261203.md): all8headings/
160sources were collected, but the fixture was missed and return failed at
`current_and_image_time_tf`. The default walking track had0.258579m error and
no extras across the three validation truths. Offline confidence0.5/0.3/0.1
each produced0/20heading7candidates from one unique pixel appearance. The
[closed record](e7-nw-validation-20261203.md) retains575raw transport losses,
failed cleanup and unverified home. Production74stops and confidence0.5 remain
unchanged; no E7/coverage pass is claimed.

The impaired old world was subsequently stopped with zero owned survivors,
after verified private-fixture removal. A fresh a956 default world was then started with a
separate clock epoch and normal launch prior; its initialization does not repair
the failed old-world restoration. Independent basic faults and the default full
mission can collect their own evidence while coverage remains pending. Both
full missions, positive-input faults, coverage resolution, report and final ZIP
remain required.

Current live regression uses the unchanged existing route at indices 5–6, two stops and 16 views, with ordinary C++ navigation and return to its actual localized start. The continuing world retains the parent a956 launch context; new Search/detector owners use 9df. The predeclared protocol requires closed raw camera/depth/TF capture, independent credited robot-pose checks, visible finite person localization, no unmatched confirmed tracks, actual home/stopped cleanup and seven-parameter restoration. Results remain pending until those checks finish. Runtime evidence: `/tmp/cse180-validation/20261203-depth10-live-regression-01`.

Observed current9df GUI evidence now supports G4: actual RViz map/localization/green marker and two Gazebo robot views during C++home return were inspected. See [the record](depth10-gui-observation-20261203.md). First adjacent-stop runtime closed with all six owned exits0 and no survivors; the second normal16-view run at indices4–5 is recording. The first protocol's imprecise failure-stop description is explicitly corrected in the second protocol; original evidence is retained.

Current interim matrix: **8/34PASS,26not passed**, from actual same-source build/unit/resource receipts and current observed GUI only. See [the receipt derivation](depth10-build-receipts-20261203.md); this is not a new build/test execution or final full acceptance.

Both current-source16-view/home qualifiers are now independently qualified (indices5–6 then4–5), with all224actual admissions corroborated against realNN/depth10/image-timeTF. Native maxima were0.062381/0.055670m; raw losses5+4 and full-scorer walking misses are retained. The current BASIC batch (service/SIGINT/clock/covariance/unreachable/detector), followed by ordinary8-view/home recoveries, is running under the predeclared existingindex4 normal0.05m tolerance. Each case must pass before the next starts. Positive depth/TF/epoch faults remain separate.

The newer evaluate-only matrix after current A4/B2/B3 evidence records **11/34PASS,23not passed**, exit1/INCOMPLETE. [Contract/motion/marker review](depth10-contract-motion-markers-20261203.md) limits B3 to224actual corroborated admissions and B2 reset to full-snapshot client clearing; positive epoch/F3/F4/full workload remain pending. The service-cancel case and8-view/home recovery passed sequential metadata review; Ctrl+C/recovery is running. Final fault credit requires the batch's independent closed review.
