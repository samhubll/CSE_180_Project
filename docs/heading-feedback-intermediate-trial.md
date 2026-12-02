# Coupled intermediate-noise/heading-feedback trial: failed12/16

The fresh ordinary-world trial on2026-12-02 at source
`2c14e39ba1361f3cefec5c702bb3bc25697ff0b9044c87e8907251e995727c67`
**failed`heading_feedback_wall_timeout` after12/16 views**,391.105737wall /
367.917sim seconds. The second repetition was not run. Independent credited
native validation also failed:46 credited sources reached **0.311281m** base
XY error, above the declared0.25m guard. Maximum yaw error0.023781rad was
inside0.10. Home was untested. The profile remains unqualified.

This coupled candidate used AMCL alpha3=.02/alpha4=.001 and segmented map-yaw
feedback. It cannot isolate either change's effect. Actual physics readback
confirmed target1.0,step.003s,gravity(0,0,-9.8). Build and177search checks
passed; detector checks had no failure and one existing skip.

The first Navigate took82.860wall seconds; tight-stop Navigate took128.881.
At tight-stop heading4, a successful Spin was followed by XY0.055520m outside
the unchanged0.05m gate. The existing second attempt correctly navigated back
inside, consuming30.115wall seconds and leaving only6.099wall seconds of the
same45-second heading budget. Another bounded Spin started, but the shared
heading deadline expired. No view/home was falsely credited. This stricter
deadline interaction is a liveness defect to correct separately from the
independent localization error. It does not justify loosening pose gates.

All four recorders exited0; native23956samples covered the failed mission.
CameraV4 saved774 empty images, no drops, and promoted two future-clock RGB
frames only after their source time. All credited and mission-processed image
references were checked separately in the audit. The initial180wall source
cohort accepted318images, excluded19warmup sources and rejected0. Its scoped
pass/A4 were true, rate1.999975simHz and source age median.264/P95.306/max.381s.
Its final`all_inputs_available` was **false**: the received AMCL pose was2.349sim
seconds old. This snapshot and narrower source-contract pass remain distinct.
The cohort ends298.851sim, before the later tight views/failure; no whole-run
source or positive-person claim follows from it.

Closed-bag replay reproduced75local+75full metric containers exactly. Local
support was91–258; every logged local scan was healthy, while maximum selected
scan-time native XY error reached0.312534m. The health score again did not prove
global accuracy. Actual post-terminal dumps verified all seven parameters
restored, and stopped/cancellation/reaping flags were true.

[Measured JSON and immutable hashes](data/heading-feedback-intermediate-trial.json)
retain outcomes, all action timings, final heading events, native guard,
camera/source flags, replay and restoration. Raw data remain under
`/tmp/cse180-validation/20261202-heading-feedback-intermediate-01/trial-01`;
only closed SQLite was inspected. Commands were:

```bash
ruby /tmp/cse180-heading-feedback-intermediate-01-trial-01-offline/quick-credited.rb
ruby /tmp/cse180-prepare-heading-feedback-analysis.rb trial-01
bash /tmp/cse180-heading-feedback-intermediate-01-trial-01-offline/run.sh
```

No final-source two-run qualification, full mission, person accuracy or complete
coverage is claimed.
