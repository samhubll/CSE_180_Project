# Positive-person staging prerequisite

Current9df used ordinary C++ Search/MRTP navigation to existing routeindex17
`(-4.5,-12.5,yaw1.571)`. The deliberately cancelled staging run ended with
**0/8 views, no home return and zero mission/fault acceptance credit**. Its driver
exited0; the original cancelled Search exit1 is retained.

Independent closure review first verified125 exact owned PID/start tokens
retired, zero outer-owner survivors and no writable descriptors across380selected
inodes. No SQL was read. Navigate actually succeeded; localized arrival errors
were0.045833m and0.055194rad. The independent stop observer passed with15.552sim
seconds of continuous stopped odometry after the terminal result. All seven
controller values matched the actual original snapshot. The separate zero-only
observer remains UNVERIFIED/exit1; only its valid zero-window subset is used.

Two stationary post-settle source images, **20400402000000** and
**20400900000000ns**, each contained a real person box at confidence
**0.8714925051**. Their RGB/array/box headers matched exactly and saved PPM hashes
were checked. Nearby bracketing raw odometry had zero linear/angular speed;
NativeV2 independently places the robot within the existing route's pose gates.
The actual Search log reported exact-time depth and955/1044valid central-ROI
pixels for both; finite map observations retained stableID0. These are logged
production observations, not an independent raw-depth/TF replay.

![Actual stationary source image, unchanged RGB pixels](assets/depth10-positive-staging-20261203.png)

The actual source image shows the frontal person with head and both feet visible.
The PNG preserves every RGB pixel from source20400900000000. The two source
stamps have identical pixels, so they do not establish varied appearances or a
numerical reliability rate. Source/native body placement for validation fixture
ID219 was checked separately; no person truth enters production navigation.
The final actual Search list contained ID0 with73distinct-image observations.

This is a **stationary visible-positive prerequisite**, not a completed view,
full search, fault-handling pass or coverage result. The original cancellation,
missing home return, observer flags and raw data remain intact. Later positive
fault cases need their own observed evidence.

[Data, exact source poses/PPMs, closure and receipt hashes](data/depth10-positive-staging-20261203.json)
point to `/tmp/cse180-validation/20261203-depth10-positive-stage17-01` and the
independent closed review. The main [progress map](finish-progress.md) records
remaining required work.
