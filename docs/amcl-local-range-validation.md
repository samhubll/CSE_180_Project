# AMCL local-range candidate

The next fresh-world trial changes one profile setting:
`amcl.ros__parameters.laser_max_range`, **100.0 →8.0 m**. All existing AMCL
alphas, model, beam count, likelihood weights, mission gates and detector
settings are retained. This is a candidate measurement-domain change, with
accuracy and mission completion still unverified.

The preceding position-then-spin run failed **8/16 views** with
`achieved_pose_gate_failed`, after 346.666234 wall seconds. Two successful
position actions were followed by accurate heading alignment, but localized
xy then exceeded the unchanged 0.05 m gate: **0.060863 m /0.000661 rad**, then
**0.111393 m /0.007915 rad**. It stopped with all cleanup flags true; home
remained unverified. The raw/native/camera recorders each exited 0. Their
recording integrity does not turn the failed mission into a pass.

The earlier [exact scan replay](scan-health-range-review.md) found distant
scene/map disagreement even with native physical-pose projection. Limiting
search's diagnostic to 8 m did not change AMCL's own matching domain. The
inference being tested is that AMCL's remaining distant inputs contribute to
heading-dependent pose changes. Other causes have not been excluded.

## Verified implementation semantics

Installed Nav2 is **1.3.12**. Its [AMCL scan preparation](https://github.com/ros-navigation/navigation2/blob/1.3.12/nav2_amcl/src/amcl_node.cpp#L781-L807)
limits effective range to the smaller sensor/configured maximum. The
[likelihood-field model](https://github.com/ros-navigation/navigation2/blob/1.3.12/nav2_amcl/src/sensors/laser/likelihood_field_model.cpp#L52-L115)
skips selected beams **at or beyond** that limit, without replacing them with
nearer beams. The actual sensor maximum is 20 m. With `z_rand=0.5` retained,
the random-likelihood term also changes from **0.025 to0.0625**. This is not
an isolated change to which beams contribute. Raw scans and navigation
costmaps retain their existing ranges.

A dynamic range update recreates laser subscriptions/models but retains the
particle filter. The fresh ordinary course launch instead reads the profile
at configuration and applies its existing configured initial pose on activation.
See [the versioned callback/startup source](https://github.com/ros-navigation/navigation2/blob/1.3.12/nav2_amcl/src/amcl_node.cpp).
The trial therefore starts a fresh owned Gazebo/Nav2 session, using the normal
course initialization. No Gazebo pose is supplied to production localization.

## Required new evidence

Use a new source-identified two-stop/16-view run with raw scans/TF, independent
native physical poses, exact processed-source camera images and the versioned
source-safety collector. Dump actual AMCL parameters before movement. Check
real position/heading phases, tight source-time views, stopped verified home
return, all six restored parameters and every recorder separately. Retain
failures. A passing short run still cannot replace the two required full
missions, person scoring, coverage, fault cases, report, archive or final suite.

The candidate build for source identity
`76fb8a60eaafa19c03fd2fb7bff5104fc38df25e32f666713f16833b68ef6c92`
passed with **142 search tests**, no failures/errors/skips, and three detector
checks with one existing skip. [Build evidence](data/amcl-local-range-build-20261202.json)
retains the logs and XML. Actual AMCL parameters are independently dumped and
checked before movement. The [live record](amcl-local-range-live-validation-20261202.md)
reports **16/16 views and stopped home return**, with errors **0.069976 m /
0.014128 rad**, in **373.854938 wall seconds**. All six parameters were
independently verified restored. The camera recorder remains `partial_inputs`
with three missing pre-home sources, although all 56 credited images and 466
processed-source references have retained images. Its aggregate record stays
false. Full missions, person accuracy and production B3/F4 proof remain pending.
