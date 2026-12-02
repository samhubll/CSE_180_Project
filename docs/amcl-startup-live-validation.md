# Initial live startup correction: mission qualification pending

Source`4454b35befc825d1be1424457f1f6999850f2711ffadc9dd8437daedd31296a3`
passed the prescribed build and200 search checks, with no failures/errors/skips.
Detector checks had no failures/errors and one existing skip. Ten focused new
tests cover prior/clock/publication guards and malformed/future AMCL responses.

The actual fresh warehouse launch read AMCL's configured map mean
`(2.12,-21.3,1.57)` and published exactly once at simulated9ms, with variances
`(.25,.25,.0685389195)`. The initializer observed a fresh AMCL pose at102ms,
with variances`(.150422297,.235689348,.048387335)`, logged completion and exited0.
This verifies application of a nonzero startup prior; it does not prove accuracy
or successful autonomous search. The[primary-source review](amcl-startup-prior-review.md)
retains why the previous automatic configured-pose path produced zero covariance.

The node requires explicit startup mode and simulated time, reads the configured
mean/frame from actual AMCL parameters, waits for active AMCL and progressing
clock, refuses an already observed pose, publishes once and verifies a fresh
finite positive-covariance response. It has a180wall-second bound and does not
perform runtime recovery or move the robot. Perception/source-time TF, actual
home recording, view tolerances, retries and scan-health limits remain required.

This trial retains the preceding12m/alpha3=.02/alpha4=.001 profile. It also uses
the course's supported headless client option to reduce GUI load; server camera
rendering remains active. This workload difference is explicit and prevents
isolated causal claims across the older GUI runs. Normal physics is still the
declared target and requires actual readback. RViz/Gazebo GUI demonstration must
be repeated on the final implementation before final completion.

[Initial build/publication evidence](data/amcl-startup-initialization-observed.json)
pins deployed binaries, exact source/configuration, actual exits and a fixed
initializer-log prefix. Independent read-only startup pose/particle recording
and the two consecutive16-view/home trials have separate evidence; their actual
results must qualify accuracy and mission behavior before adoption. Prior failed
trials remain failed.
