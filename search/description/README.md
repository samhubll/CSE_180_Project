# Effective DiffDrive track candidate

The generated `turtlebot4-calibrated.urdf` changes the stock Gazebo DiffDrive
plugin's effective `wheel_separation` from 0.233 m to 0.246474077 m. Physical
wheel joint positions, wheel radius, collision shapes, friction and sensors
remain stock. This is an effective kinematic calibration, not a correction to
the measured physical wheel track.

The scale 1.0578286559445922 was fitted from source-time laser scan rotation
registration against encoder odometry in 16 closed pure-turn intervals. Scan
registration used neither the map nor native model poses; native poses were
used afterwards for independent validation. The fit and its source identity
are pinned in `calibration.json`. This cohort is not a held-out test.

At build time, `scripts/newcalibrated-description.rb` expands the installed
stock xacro. It checks all 13 upstream xacro hashes and the complete expanded
stock semantic hash. After replacing the one plugin field, it restores that
field in memory and requires the entire XML tree to equal stock. An upstream
change therefore requires review rather than an automatic recalibration. The
installed stock expansion, candidate and `provenance.json` record the actual
generated artifacts.

The one-field diff has been reviewed and the warehouse launch selects the
candidate by default for prospective live validation. Select it explicitly with:

```bash
bash scripts/project.sh warehouse /tmp/cse180-calibrated-warehouse-01 use_calibrated_description:=true
```

Use `use_calibrated_description:=false` to select stock. An explicit
`robot_sdf:=...` retains precedence. The course launch still runs
xacro and spawns from the resulting robot description. No additional ROS node
or odometry/TF authority is introduced. AMCL remains the map pose source.

The plugin uses its separation for both commanded wheel speeds and odometry,
so this changes the physical response to angular commands too. Fresh positive
and negative turns, straight travel and curved travel are required before
adoption. The prospective turn criterion is an encoder/scan yaw scale within
0.01 of one; native motion is checked independently. Runtime calibration,
mission accuracy and final acceptance remain unverified by these build tests.
