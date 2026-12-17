# Headless recording of a simulated cycle (`tools/viz/`)

`record_cycle.sh` records one OMTS cycle of a deployed simulation into an MP4
on a machine without a display: RViz renders the solution's world state on a
virtual X display while the cycle runs, and ffmpeg grabs it.

```bash
tools/viz/record_cycle.sh /tmp/omts_cycle.mp4
```

`docs/omts_cycle_amd_workstation.mp4` is such a recording (blind grid pick,
one cycle in real time, Ryzen AI Max+ PRO 395 workstation), and
`docs/omts_cycle_amd_workstation_5x.mp4` is its 5x time-lapse. The camera
angle is the one of `configs/omts/omts.rviz`, pulled back to keep the raised
arm in view.

## Why the marker relay

The Flowstate ROS bridge publishes `/workcell_markers` for ROS 2 Lyrical:
meshes use the `service://` resource scheme and their poses assume an RViz
that turns glTF's Y-up meshes to Z-up on load. `marker_relay.py` makes them
usable on ROS 2 Jazzy (Ubuntu 24.04): it fetches each mesh once through the
`GetResource` service, republishes the markers on `/workcell_markers_local`
with `file://` meshes, locks them to their TF frames, and applies the Y-up
rotation. It needs `resource_retriever_interfaces` built for Jazzy (plain
CMake build of that package from `ros2/resource_retriever_service`).

## Mesh fix-ups

`glb_fixups.py` rewrites each fetched mesh so that Jazzy's RViz draws it
correctly: embedded textures are replaced by their average colour (they render
almost black otherwise), and every triangle is added a second time with
reversed winding and negated normals (the wrist links, gripper and wrist camera
are otherwise drawn as hollow shells, because their front faces get culled).

## Time-lapse

`TIMELAPSE=5 tools/viz/record_cycle.sh out.mp4` also writes `out_5x.mp4`.
The simulation itself runs at real-time factor 1.0, so a faster video is a
time-lapse of the same motion, as is `docs/omts.gif`.

If the scene stays empty, restart the bridge pod
(`kubectl delete pod -n app-resources rs-flowstate-ros-bridge-0`); it only
publishes the workcell on change.
