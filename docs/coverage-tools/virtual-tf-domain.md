# Configured virtual TF is planar; rendered camera pose is separate

This is a read-only source/configuration inference for the installed course
stack, conditional on unchanged configuration and a single authority per TF
edge. It does not add a production gate or claim transport acceptance.

The installed Gazebo Sim release is 8.11.0. Its configured DiffDrive publishes
`odom → base_link` on Gazebo `tf`. The pinned
[DiffDrive source](https://raw.githubusercontent.com/gazebosim/gz-sim/gz-sim8_8.11.0/src/systems/diff_drive/DiffDrive.cc)
constructs wheel odometry using x/y and a yaw-only quaternion, then copies that
pose into its TF message. Unset translation z is zero. This producer does not
copy physical body pitch, roll or height into wheel-odometry TF.

The configured `/tf` bridge uses `Pose_V → TFMessage`. The pinned ros_gz_bridge
1.0.22 [TF conversion](https://raw.githubusercontent.com/gazebosim/ros_gz/1.0.22/ros_gz_bridge/src/convert/tf2_msgs.cpp)
and [pose conversion](https://raw.githubusercontent.com/gazebosim/ros_gz/1.0.22/ros_gz_bridge/src/convert/geometry_msgs.cpp)
preserve translation/quaternion components. `base_link → base_footprint` is a
fixed identity joint. AMCL 1.3.12 is configured for map, odom and
base_footprint; its pinned
[calculateMaptoOdomTransform implementation](https://raw.githubusercontent.com/ros-navigation/navigation2/1.3.12/nav2_amcl/src/amcl_node.cpp)
constructs the map-to-base hypothesis from planar x/y/yaw with z=0. Composing
that with planar odometry leaves map-to-odom planar.

The fixed mount chain has x=-0.118+0.0584=-0.0596 m and
z=0.03+0.0642+0.05257+0.09676=0.24353 m. Pre-optical camera joints have zero
RPY; the optical rotation is (-π/2,0,-π/2). Therefore this **configured virtual
TF chain** gives optical z=0.24353 m and optical up parallel to map z at all
normal source times, apart from numerical roundoff. The planar experiment
uses z=[0.24352999,0.24353001] m and zero residual rotation; its numerical
roundoff margin is distinct from a physical tilt allowance.

Local input hashes are in [the global record](../data/coverage-global-audit.json).
The relevant installed files are:

- `/opt/ros/jazzy/share/nav2_minimal_tb4_description/urdf/icreate/create3.urdf.xacro`
- `/opt/ros/jazzy/share/nav2_minimal_tb4_description/urdf/standard/turtlebot4.urdf.xacro`
- `/opt/ros/jazzy/share/nav2_minimal_tb4_description/urdf/sensors/camera_bracket.urdf.xacro`
- `/opt/ros/jazzy/share/nav2_minimal_tb4_description/urdf/sensors/oakd.urdf.xacro`
- `/opt/ros/jazzy/share/nav2_minimal_tb4_sim/configs/tb4_bridge.yaml`

The AMCL frame/TF settings above were read from an earlier generated launch
parameter file, `/tmp/launch_params_n9dqd2fe`. That temporary file no longer
exists at packaging time and has no retained content hash. Thus the structural
argument is conditional on those declared settings; installed file hashes
alone do not establish the parameters active in a later launch. Future full
source-time TF records must be checked independently.

Observed corroboration is separate: 138 source-time records in the retained
`20261201-recovery-11/smoke/environment.json` have optical z≈0.24353 m and
optical-up tilt≤1.4787793e-6 degrees. That probe's **B3 transport check failed**
on an early unavailable historical transform. This geometry audit preserves
that failure and does not retrospectively issue PASS.

Virtual planarity does not prove the physical Gazebo renderer has the same
pose. Wheel integration omits physical body tilt/height/slip; AMCL registration
may be inaccurate. Duplicate TF publishers, changed static calibration,
different bridge/odometry implementations or corrupted transforms fall
outside this inference. Full executed source-time 3D TF, physical scene/render
registration, visual occluders, actual central-ROI depth and recognition remain
separate evidence requirements.
