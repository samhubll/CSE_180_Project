# Northern Stop38 visibility diagnostic, 2026-12-03

The private Stop38 test completed eight headings and returned home, but its
harness **failed with exit124**. Its 160 credited northern images contained
**zero person boxes**. Closed camera/depth and independent physical-camera
geometry support shelf occlusion at the tested female fixture, rather than
missing field of view or insufficient valid depth. **E7 remains unproved.**

Production parent was `a956b5b7…`; the private 20-images-per-heading controller
was `5f9038d2…`. It tested the existing route Stop38/index37. The source fixture
and known person positions were used only for validation; no pose was supplied
to localization, navigation or the detector. No production route changed.

The internal hold completed 8/8 headings in 762.907 wall / 634.683 simulated
seconds and reported stopped cleanup. Recorded map-home error was 0.050370 m /
0.038800 rad. Hold, Native, camera and raw-recorder exits were zero. The owned
driver exited124 during a recorder/terminal closure race, leaving the intended
post-terminal stopped-odometry capture and immediate seven-parameter readback
missing. Internal success does not replace those missing checks. Later stopped
readiness and parameter readbacks belong to the next trial, not this run.

Independent guards verified all four capture PID/start tokens and owned driver
absent, zero owned survivors and no writable canonical descriptors before the
single FILE-zstd conversion and readonly SQLite analysis. The separate closed
adapter verified every one of 1,280 PPM/header/raw-RGB/raw-array joins.

The complete camera capture contained **1,271 empty and nine nonempty arrays**,
with nine genuine NN boxes. All nine positives occurred at source times
2044.902–2051.400 s, after the last northern credit at 1940.400 s, during return.
Independent physical-camera projections place the default standing person's
declared body center within 1.8 pixels of every actual box center; the northern
fixture projects outside the image then. Root inspected lossless saved images
showing that tiny standing person among the shelves. These late positives do
not count toward the northern viewing cohort. All nine were eligible for offline
C++ depth/TF replay, while the actual production observation fence rejected them;
actual person localizations were **zero**.

At heading5 source 1903.401 s, the Native base was (-3.410169, 24.379681), yaw
−2.322127 rad. Using Native roll/pitch/z and the actual saved RSP optical mount,
the physical camera was (-3.368754, 24.424018, 0.238816). The fixture root's
horizontal camera range was **4.95955 m**. Across all160credits, maximum
map-versus-Native base discrepancy was 0.204367 m / 0.007116 rad.

All 20 heading5 sources have exact RGB, CameraInfo and depth headers: depth
source delta **0 ns**, 32FC1 little-endian metres. Current raw calibration exactly
matches fx 221.76500407999384, fy 221.76500407999382, center (160,120).
The declared source visual's 17,041 transformed vertices project fully inside
u169.32–193.69 / v56.39–132.07, at optical Z4.502–5.125 m. Its explicit COLLADA/SDF
interpretation is the existing reviewed source model; renderer equivalence is
not independently certified.

A geometric central50% rectangle of that projection is **not a detector box**.
It has 507 pixels, 495 valid (97.63%), median depth **4.504909 m**. Pixel (182,94)
has depth **4.423018 m**, versus root+0.9 m expected optical Z **4.945093 m**.
Its independent Native-camera reprojection is (-6.707025,21.492975,0.776824),
consistent with shelf1's east face. Of 964 unique rounded source-vertex pixels,
940 have valid depth; 687 are over0.10 m shallower than the nearest projected
vertex, 233 within0.10 m and20 deeper. These vertex samples are not a rendered
occlusion percentage. Actual foreground depth, the saved shelf image and source
rays support occlusion. There was no northern NN box on which to evaluate an
actual person ROI or claim a usable localization range.

The fixed source collision boxes also intercept trunk rays before the fixture.
Existing Stop39/index38, (-3.775,24.545), heading offset pi/16, was inspected only
as an unchanged preplanned alternative. Finite nominal and single-observed-bias
probes used XY offsets ±0.05 m and the full parent yaw tolerance ±10 degrees.
They frame the declared visual but retain shelf intersections; **clear body
visibility or a detection benefit is not proved for Stop39**. The observed bias
was a validation scenario, never a ROS correction or a bound on future error.
Earlier narrower yaw probes remain supplemental. No new viewpoint was selected
using fixture coordinates, and no complete or continuous coverage follows.

The [data packet](data/e7-north-stop38-visibility-20261203.json) retains original
statuses, exact sources, nine confidence samples, all20depth diagnostics and
frozen artifact hashes. Raw data, images and private helpers remain outside Git;
their paths and scope are recorded without claiming checkout-only portability.
The next step is a geometry-selected, separately validated viewpoint. Prior
failed qualifications and this failed harness remain failed; positive recognition,
E7, full-route missions and complete coverage remain separate requirements.
