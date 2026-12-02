# Full measured laser domain: candidate, not an accuracy result

Source `6bafff53f278b0b4c5132988ef2f34fc0e0870881da8cfef2bd13b923804ea76`
changes only AMCL's `laser_max_range` from 12 to the verified sensor limit of
20 m, plus a comment. Motion alphas, ordinary startup prior, calibrated drive,
confidence, source-time depth/TF, pose gates, retries and home behavior remain
unchanged. The control scan-quality domain remains 8 m; this change does not
extend the camera's measured usable range.

The [measured source-only comparison](amcl-current-domain-observability.md)
preceded native post-scoring. At four stationary sources, the 99% near-peak Y
band shrank from 1.15–1.475 m at R12 to 0.15–0.30 m at R20. The change admits
additional actual rays and changes the uniform likelihood density from
0.5/12 to 0.5/20. Bad long returns remain in the record. Independent grid-mode
scores are not live AMCL accuracy or a localization correction; no grid offset
was supplied to ROS.

The prescribed build and automated suite exited 0: 217 Search checks and three
detector checks, zero failures, one existing detector skip. Overall acceptance
remains incomplete with 27 required checks not passed. Two fresh 16-view/home
qualifications were declared with the unchanged 0.25 m/0.10 rad native limits
and actual cleanup/capture/restoration checks. Their results remain pending.
The separately validated CameraV5 reliable RGB recorder replaces V4 for these
captures; its transport change does not alter production perception.

[The build receipt](data/amcl-r20-candidate-20261202.json) pins the exact YAML
and actual command outputs. Successful smoke/full missions, person scoring,
required faults, full coverage, report and final package remain unverified.
