# Observed depth-limit candidate demonstration

Source identity `9df914ef…` (depth limit10m) was running the normal C++ two-stop
smoke route and home return. Root visually inspected the actual display:

- RViz showed the warehouse map, localization/robot overlays, Global Status OK,
  and the green confirmed-person marker.
- Gazebo showed the robot in both saved views, with changed position/orientation
  and surrounding scenery during the ordinary C++ return action.

The supporting independent native samples read after the two Gazebo screenshots
changed by0.333414m horizontally and1.374406rad in yaw. They are **not exact
screenshot exposure timestamps**. Native truth was used only as independent
observation support; it sent no robot goals or localization inputs.

GUI commands selected the robot and camera-follow offset through `/gui/move_to`,
`/gui/follow/offset` and `/gui/follow`. Robot movement remained owned by Search.
The GUI was closed afterward through its verified owned PID/start token; the
world and RViz were separate owners.

Actual screenshots, without generated content:

- [RViz map and confirmed marker](assets/depth10-demo-rviz-confirmed-map.png)
- [Gazebo first robot view](assets/depth10-demo-gazebo-robot-01.png)
- [Gazebo later robot view](assets/depth10-demo-gazebo-robot-02.png)

The [review receipt](data/depth10-gui-observation-20261203.json) retains file
hashes and scope. This supports the observed-GUI requirement G4 only. The short
mission's independent source/pose/person audit, full missions, coverage, final
report, packaging and conjunctive acceptance remain separate requirements.
