# Mesh grasp planning (`src/grasping/`)

The `antipodal_mesh` grasp planner picks a Robotiq Hand-E grasp from the
workpiece's triangle mesh instead of its bounding box, so curved and non-cuboid
parts can be picked. It is named after its assumption of two opposing
(antipodal) jaw contacts, so planners for other gripper kinds on a mesh, such
as suction, can sit next to it.

## How it works

After perception updates the workpiece pose, the pick opens the gripper and
runs the [`antipodal_mesh_plan_grasp`](../skills/antipodal_mesh_plan_grasp/) skill, which:

1. Generates top-down candidates ([`candidates.py`](candidates.py)): it
   samples points on the near-vertical faces of the mesh, casts a ray from each
   point through the part to the opposite contact, and keeps pairs that fit the
   0 to 48 mm jaw opening, whose normals oppose each other within 15 degrees,
   and whose contacts stay at least 5 mm below the part's top and above its
   bottom. Contacts also stay at most 29 mm below the top, so that tall parts
   do not hit the finger mounts (`finger_reach_m` in the gripper catalogue).
   Along each finger's closing line the open finger, including its
   8 mm fingertip, must start outside the part and reach its contact without
   crossing the mesh. At both pad edges the finger body plus 2 mm must be clear,
   so a concave part may still curve in front of a pad edge. Candidates are
   ranked by pad support first. With 10 mm of overhang allowed at either end
   of the 21 mm pad, the planner checks the ends of the central 1 mm span.
   An end counts as supported when the face lies within 2 mm of the planned
   contact there. Grasps with all four
   ends supported come first; partially supported grasps follow only as a
   fallback, most supported ends first. Within each group, candidates closest
   to the part's center (volume centroid, at mid-height) come
   first, then those whose normals oppose each other most directly. Setting
   `pad_width_m` to 0 in the gripper catalogue disables the pad checks.
2. Checks candidates in that order with Core's motion planner: collision-checked
   inverse kinematics at the pregrasp (jaws open), then a collision-checked
   Cartesian-linear plan to the grasp. This uses
   Core's own collision models of the gripper, the part, the table and the
   enclosure. If either check fails, the planner rotates both poses 180°
   about the tool's approach axis and repeats the checks with the jaws swapped.
   Both orientations count as one candidate toward `max_candidates`.
3. Writes the first candidate that passes to the `grasp` and `pre_grasp`
   frames, creating missing frames on `root`. If none passes, the skill fails.

The pick then moves linearly to the grasp pose instead of touching down with
force control first, closes the gripper and lifts. The unload does the same: it
plans a new grasp on the part where the robot placed it, using separate
`grasp_unload` and `pre_grasp_unload` frames so the infeed return targets stay
unchanged (the suffix follows the configured grasp frame names).

Because the unload grasp can hold the part differently from the infeed pick, the
skill also saves the part's pose relative to the pick in a `grasp_workpiece`
frame (a child of `grasp`, so it follows the random return shift). Before the
return, the tool target becomes `world_T_tool = world_T_grasp_workpiece *
part_T_tool`, using the current grip, in `grasp_return` and `pre_grasp_return`.
The return then seats the part at its original table pose. It uses the plain
cycle standoff and no fallback offset, because mesh picks do not retract
15 mm before closing.

## Code layout

- [`candidates.py`](candidates.py): assembles and ranks top-down grasp poses.
- [`clearance.py`](clearance.py): checks the closing path at the finger centers and pad edges.
- [`contacts.py`](contacts.py): samples opposing contacts and checks pad-end support.
- [`mesh.py`](mesh.py): validates meshes, transforms triangles, and intersects rays.
- [`params.py`](params.py): defines gripper geometry and search parameters.

## Configuration

```yaml
grasp:
  planner: "antipodal_mesh"
  antipodal_mesh:
    gripper: "robotiq_hande" # required
    pregrasp_distance_m: 0.1 # default
    max_approach_tilt_deg: 10.0 # default
    contact_edge_margin_m: 0.005 # default
    collision_margin_m: 0.002 # default
```

Or select it for one run with `--grasp_planner=antipodal_mesh`.

`grasp.antipodal_mesh.gripper` names a gripper in
[`configs/common/grippers.yaml`](../../configs/common/grippers.yaml); there is
no default. To plan for another parallel-jaw gripper, add it there.

The skill plans on the workpiece's visual mesh, the `.glb` its SDF names, which
it reads from the Object World. That mesh must be closed and outward facing,
with at most 25,000 triangles
(`max_triangles`). Validation rejects open edges, inconsistent
winding, nonmanifold edges and degenerate triangles; duplicated seam vertices
are matched by their coordinates.

### Search parameters

These `grasp.antipodal_mesh` settings tune the candidate search. A setting
left out uses the default. Planning time grows with `num_samples` times the
mesh's triangle count; see the measured
[planning times](../../tools/grasping/README.md#benchmark).

| Name | Default | Bounds | Meaning |
| :--- | :--- | :--- | :--- |
| `num_samples` | 4000 | integer, 1 to 20000 | Contact points sampled on the part's side faces. |
| `max_candidates` | 20 | integer, 1 to 1000 | Maximum grasps to generate and check, best first. Stops at the first feasible grasp. |
| `seed` | 42 | integer, 0 to 2147483647 | Sampling seed; the same seed gives the same grasps. |
| `max_triangles` | 25000 | integer, 1 to 100000 | Meshes with more triangles are rejected. |
| `friction_cone_half_angle_deg` | 15.0 | (0, 90) | Max angle of jaw axis to face normal. |
| `pad_contact_tolerance_m` | 0.002 | [0, 0.01] | Gap at which a pad end still touches. |
| `pad_edge_approach_clearance_m` | 0.002 | [0, 0.01] | Room past the finger at pad edges. |
| `dedup_position_m` | 0.002 | (0, 0.05] | Grasps closer than this, and within `dedup_yaw_deg`, count as one. |
| `dedup_yaw_deg` | 10.0 | (0, 180] | Yaw within which close grasps count as one. |

## Demo workpieces (Lab BB-01)

The lab cell runs `raw_stock_2x3x5` (the default), `banana`, `banana_scanned`
(an 8 408-triangle scan of a real banana), `bracket` or `pliers_scanned` (a
19 710-triangle scan of real pliers; needs the 25 000-triangle limit). The
demo parts are placed by `configs/lab_bb_01_objects/`. Perception finds the
part in the image from a text prompt, then fits its mesh, from the scene
object `ai.intrinsic.$WORKPIECE`, to get the pose. Registering saves the
prompt and the mesh as the pose estimator
`ai.intrinsic.${WORKPIECE}_estimator_text`, which the app uses:

| `WORKPIECE` | `TEXT_PROMPT` |
| :--- | :--- |
| `banana` | `banana` |
| `banana_scanned` | `banana` |
| `bracket` | `U-shaped bracket` |
| `pliers_scanned` | `pliers` |

Set both variables once, then run the steps below in the same shell.

1. Choose the workpiece:

   ```bash
   WORKPIECE=banana
   TEXT_PROMPT="banana"
   ```

2. Deploy the lab cell with the workpiece in simulation:

   ```bash
   bazel run //:omts_solution -c opt \
     --//:setup=lab_bb_01 --//:workpiece="$WORKPIECE" -- \
     --address=localhost:17080 \
     --operation_mode=sim
   ```

3. Register the workpiece's pose estimator. This needs the pose estimator
   models from section 4.1 of the top-level README. Repeat it after every
   deploy.

   ```bash
   bazel run @intrinsic-core//intrinsic_perception/intrinsic/perception/service/tools:register_using_ioc_train_service -- \
     --address=localhost:17080 \
     --scene_object_id="ai.intrinsic.$WORKPIECE" \
     --pose_estimator_id="ai.intrinsic.${WORKPIECE}_estimator_text" \
     --confidence_threshold=0.15 \
     --visibility_threshold=0.15 \
     --text_prompt="$TEXT_PROMPT"
   ```

4. Run one cycle with the antipodal mesh planner:

   ```bash
   bazel run //src:omts_app -- \
     --address=localhost:17080 \
     --config=configs/lab_bb_01/app_config.yaml \
     --workpiece="$WORKPIECE" \
     --grasp_planner=antipodal_mesh
   ```

## Limits

- Only the Hand-E is modeled (`configs/common/grippers.yaml`).
- Only top-down grasps are planned.
- Mass, friction and holding force are not modeled. The simulated gripper
  welds the part to a finger when it closes while touching it, and holds
  nothing otherwise. A simulated lift shows that the fingers reached the
  part, not that the grasp would hold.
- In the Lab BB-01 simulation the table's collision surface is 1.4 mm below the
  visible table, so parts rest slightly sunk into it; and Gazebo pads mesh
  colliders when it decomposes them into convex pieces, so the fingers stop
  short of curved parts (about 2.6 mm per side on the banana).
