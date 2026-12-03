# Serialized image-header QoS comparison (validation only)

`qos_header_compare.cpp` is byte-identical to the actually built C++ tool. It
compares `/rgbd_camera/depth_image` and `/rgbd_camera/image`, each with volatile
keep-last BE5, BE50, R5 and R50. Generic serialized callbacks inspect only the
CDR Header prefix; no typed Image deserialization or application pixel copies.
There are no image, point, detection, pose, goal or velocity publishers.
Simulation time and explicit validation acknowledgement are mandatory.

From the repository in the configured ROS2 Jazzy container:

```bash
source scripts/ros-env.bash
probe_build=/tmp/cse180-image-header-qos-rebuild
nice -n15 cmake -S docs/validation-tools/image-transport-probe \
 -B "$probe_build" -DCMAKE_BUILD_TYPE=Release
nice -n15 cmake --build "$probe_build" -j1
"$probe_build/qos_header_compare" --self-test
"$probe_build/qos_header_compare" --capabilities
```

Both diagnostic branches exit BEFORE `rclcpp::init`. They do not run a live
measurement. Check actual offered QoS before requesting reliable readers.
Root/operator alone owns simulation and a new live measurement:

```bash
"$probe_build/qos_header_compare" --ros-args \
 -p use_sim_time:=true -p start_type_description_service:=false \
 -p acknowledge_validation:=true -p duration_wall_sec:=30.0 \
 -p source_identity:="$(ruby scripts/acceptance-results.rb --identity)" \
 -p output_path:=/ABSOLUTE/NEW/header-comparison.json
```

Do not overwrite an existing measurement. Record owner PID/start, real exit and
zero survivors, and verify no selected writable FDs before offline analysis.
No Nav2 or motion action is used. The node bounds samples at 20000 per reader.
A completed probe is not a project acceptance/reliability PASS.

For each topic, use the maximum first source and minimum last source across
readers as a common source window; compare each reader’s distinct stamps to
the observed union INSIDE that window. Top-level full-window union/counts are
not the common denominator. Every distinct source stamp is retained so this
calculation is reproducible. Arrival age is callback-time ROS clock minus
source time, not Search delivery/processing age.

`criterion-20261203.json` is the exact original PREDECLARED target.
`observed/comparison-20261203.json` contains header/metadata only, no pixels.
`build-receipt.json` preserves the actual original absolute build paths, source
and ELF hashes and exit 0 / pre-ROS 11-check result; paths are not relabelled as a
new build. `observed/self-test.json` and `observed/capabilities.json` are actual original
pre-ROS receipts. The published conclusion is in
`../../depth10-image-transport-probe-20261203.md`: all four readers matched the
common window; no Search efficacy or causal QoS conclusion follows.
