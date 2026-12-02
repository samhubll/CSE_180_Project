# LFP configuration candidate, 2026-12-02

The stationary [likelihood-scoring comparison](amcl-likelihood-scoring-diagnostic-20261202.md)
passed all eight declared sensor criteria and the independent 0.25m pose guard.
That bounded result supports a **fresh configuration trial**, rather than a
mission or person-accuracy claim. Its inherited particle history followed the
retained failed rotation-noise experiment; it does not establish fresh-start
reliability.

The candidate changes only `laser_model_type: likelihood_field_prob` plus YAML
comments. Alpha4 remains0.001; map, robot, startup prior, other AMCL settings,
C++ perception/mission code, confidence, source-time TF/depth and all acceptance
gates stay unchanged. Production identity is
`8a1913b4b46b1b5edb0a5bb81ed3b430b94ef8dae548827bc03b912ac67ba4d1`.

`bash scripts/acceptance.sh --automated` performed the prescribed build and
fresh scoped checks:217 Search tests passed; detector reported3 tests with one
existing skip and no failures/errors. All six command exits were0 and source
identity remained unchanged. Automated mode exited0 with7/34 gates PASS;
**27 required gates remain not passed and overall acceptance is INCOMPLETE**.

The previous owned world/detector were explicitly stopped after model
restoration and closed captures. The warehouse reported0 surviving owned
processes and exit143 from the requested TERM; exit143 is not called exit0.
Next: launch a fresh normal Gazebo world, verify actual source/profile and
sensor inputs, then complete two16-view transit/scan/home qualification runs.
Full routes, positive-person/fault/coverage checks, final PDF and final ZIP
remain required. [Build receipt](data/amcl-lfp-candidate-20261202.json).

The actual two-short repetition has now closed. Both internally completed
16/16 and home, with all six exits0, stopped cleanup and restored parameters.
Trial1 qualified: credited-source Native xy/yaw maxima0.097425m/0.004055rad.
Trial2 **failed** its unchanged0.25m credited-source limit: maximum0.330539m
(yaw0.004372rad). Trial2 map-home return was0.066313m/0.052999rad; return
success does not override its accuracy failure. Only1/2 runs qualified.
The second failure is concentrated at waypoint2 and mainly positive map-Y
bias. Source/header/TF/PPM checks passed; the cause of the tight biased filter
is being investigated from closed recordings. E7, faults and full missions
remain unstarted on this candidate; no source threshold was relaxed.
