# Twelve-meter AMCL trial: failed

The fresh trial **failed 0/16 views**, with home unverified, because bounded
localization recovery expired. It does not validate the 12 m candidate,
heading-feedback timing fix, full mission, person accuracy or E7 coverage.
The [closed-run evidence](data/amcl-twelve-meter-live-validation-20261202.json)
pins the actual profile, immutable deployed binaries, recorder results and
independent scan/native/image audits.

Run: `/tmp/cse180-validation/20261202-hour-range12-01/trial-01/`.
Source identity:
`d7a069b7a8c2c703fc39720d019685d9112e17e747b225e27687180854cbdd2b`.
Search reported `localization_recovery_wall_timeout` after **100.802256 wall
seconds /57.549 simulated seconds**. Mission and driver exits were 1;
raw-bag, native, source-camera and source-safety exits were 0. Recording
integrity passes remain separate from the failed mission outcome.

## Profile and actual failure

The pre-run AMCL dump verifies likelihood_field, laser maximum **12 m**,
180 beams, sigma_hit 0.2, z_hit/z_rand 0.5, update thresholds 0.05 m/rad,
alpha3 **0.02**, alpha4 **0.001**, other alphas **0.2**, and simulated time.
Search health still uses **all real rays within 8 m**, support ≥40,
median ≤0.20 m and P90 ≤0.50 m. Camera/person range and all actual
view/home/perception gates remain unchanged.

The first Navigate was interrupted for localization uncertainty after
63.727164 wall seconds. No Spin, heading-feedback phase or view completed.
At source **128.502 simulated seconds**, scan support was 109, median
0.222426402 m and P90 0.239999995 m: sufficient support, but the median
exceeded the retained limit. Search stopped/cancelled the action and began
bounded recovery. All ten no-motion requests received acknowledgements;
**zero healthy sources** were credited. Recovery expired after
**30.049232 wall seconds**. An acknowledgement is not a healthy scan or
permission to resume motion.

At the final source 148.302 s, local support was 108 and median/P90
**0.240/0.360 m**. The separate full-range diagnostic had support 155 and
P90 1.295513 m; it was not used for readiness. The final Search result says
stopped, cancellation acknowledged and worker reaped. An actual post-terminal
parameter dump independently confirms all seven navigation parameters restored,
including the originally true GoalAngleCritic flag. No separate action/command
stop observer was used for this trial.

## Independent closed-recording checks

The decoder checked the finalized SQLite recording before analysis; integrity
reported `ok`. Same-source replay of the unchanged C++ distance field reproduced
**39/39 logged metric containers** exactly, across **23 distinct sources**:
26 local and 13 nested full-range records, zero mismatches. Fifteen selected
local sources remained rejected. Support across the selected local sources
was 91–245. These are logged sources, not every one of Search's 95 processed
quality updates. The queue peaked at 19 of 40 entries; one scan expired.

Native recorder v2 retained **8,760** finite, strictly increasing exact
`turtlebot4` root rows, 41.472–149.763 s, maximum source gap **21 ms**.
Its actual bytes and SHA-256 match metadata, and it covers the mission interval
92.205–149.754 s. Native truth was never supplied to localization or goals.

The source-time probe retained 214 processed image records. **141** pair with
native brackets no farther than 50 ms; **73** later stationary records fall
after native recording and remain explicitly unscored. No extrapolation is
used, and none of those skips lies inside the mission interval.

| Native/map diagnostic | Pairs | XY median /P95 /maximum |
|---|---:|---:|
| Available image-time probe records | 141 | 0.043972 /0.303531 /0.308637 m |
| Probe records inside mission interval | 115 | 0.047058 /0.303591 /0.308637 m |
| Recorded AMCL means with native brackets | 146 | 0.044967 /0.300555 /0.308636 m |

P95 here uses the retained nearest-rank method. The decoded interval has 147
AMCL samples; one predates native recording. At the last native-paired image,
149.400 s, the robot was stationary by the source odometry record, yet direct
map/native XY error remained **0.299168 m**, yaw **0.020441 rad**. The last
recorded AMCL mean at 135.000 s has the same error within rounding. These are
robot-localization diagnostics, not person-position errors or a claim that
range alone caused the discrepancy.

There are **zero credited views and zero credited image sources**. The
predeclared credited-image native guard is therefore **UNVERIFIED**, not a
vacuous pass. Other mission-time diagnostic pairs exceed 0.25 m, so global
accuracy also remains unresolved.

Source-camera v4 saved **161 actual empty-array RGB PPMs**. Every PPM's header,
320×240 payload size, hash, exact array/source timestamp and source identity
was independently checked. Thirteen warmup callbacks were explicitly excluded;
no positive boxes or deferred-RGB release witness occurred. Empty arrays do
not establish detector recall, person absence, depth support or accuracy.
The separate source probe reports A4 and motion-source-contract checks true,
214 processed sources at 1.990636 simulated Hz and maximum latency 0.396
simulated seconds; its full B3 acceptance flag remains false. This finite
cohort, including a post-mission tail, is not whole-mission perception proof.

## Reproduction and interpretation

The offline directory `/tmp/cse180-hour-range12-trial01-offline/` contains
`scan-driver.rb`, exact replay outputs and `native-camera-audit.py`. The Ruby
driver is a separately saved adaptation of the earlier closed-run reader;
it uses the preserved all-real-ray helper and existing C++ evaluator. Preserve
the original artifacts and change its output BASE to a new directory before
rerunning:

```bash
nice -n 15 ruby /tmp/cse180-hour-range12-trial01-offline/scan-driver.rb
nice -n 15 python3 /tmp/cse180-hour-range12-trial01-offline/native-camera-audit.py
```

Neither command launches ROS or supplies truth to production. The JSON pins
raw inputs, scripts, evaluator and five deployed snapshots rather than
rehashing a future overwritten installation. No active SQLite database or
growing world/detector log was inspected for this packet.

The [preceding range/objective review](amcl-twelve-meter-review.md) remains
useful offline evidence, but this actual failure contradicts adoption on that
basis. Fresh initialization, changed filter history and the prior profile
prevent an isolated causal conclusion. No further tuning or retrospective
pass is implied; required repeated 16-view/home and full acceptance remain
incomplete.
