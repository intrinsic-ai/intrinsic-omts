# Mesh Grasp Tools (`tools/grasping/`)

Offline checks of the `antipodal_mesh` grasp planner. No cluster, simulator or
robot is needed.

## Plot planned grasps

```bash
bazel run //tools/grasping:plot_grasps -- [--config PATH] [--top 5] \
  [--output_dir /tmp/grasp_plots] GLB [GLB ...]
```

The part rests on z = 0, unrotated. The planner uses the gripper and
`grasp.antipodal_mesh` settings of `--config` (default
`configs/lab_bb_01/app_config.yaml`). Reachability and collisions are not
checked. Each GLB gives `<output_dir>/<stem>_grasps.png`; the exit status is 1
if any GLB got no grasps.

The PNG shows, in millimetres:

- Light grey: the mesh, from above (x, y) and from the side (x, z).
- Red: the best grasp. Blue: the other grasps, up to `--top` in total.
- Top view, thick lines: the two finger pads.
- Top view, thin line: the closing direction between the two contacts.
- Top view, number: the grasp's rank, at the contact centre.
- Side view, line: the approach from the pre-grasp to the contact centre.
- Side view, dots: the two contacts.

## Benchmark

Time one grasp plan per mesh, with the settings of `--config` (default
`configs/lab_bb_01/app_config.yaml`). Reading the GLB is not timed.

```bash
bazel run //tools/grasping:benchmark_grasps -- [--config PATH] \
  [--repeats 5] GLB [GLB ...]
```

The table below is from 2026-12-14, with the default config and:

```bash
bazel run //tools/grasping:benchmark_grasps -- --repeats 5 \
  models/banana/banana.glb models/bracket/bracket.glb \
  models/banana_scanned/banana_scanned.glb \
  models/pliers_scanned/pliers_scanned.glb
```

CPU: Intel(R) Core(TM) Ultra 9 285; num_samples 4000; repeats 5

| Model | Triangles | Grasps | Median s | Min s | Max s |
| :--- | ---: | ---: | ---: | ---: | ---: |
| banana | 240 | 20 | 0.04 | 0.04 | 0.05 |
| bracket | 92 | 20 | 0.04 | 0.04 | 0.04 |
| banana_scanned | 8408 | 20 | 1.91 | 1.90 | 1.94 |
| pliers_scanned | 19710 | 20 | 4.73 | 4.72 | 4.75 |

Measured while other builds may run; rerun the command for current numbers.

## Check a new model

1. Export a GLB in metres with one mesh and one root node without a transform,
   in its resting orientation, Z up.
2. Run `bazel run //tools/grasping:plot_grasps -- ~/Downloads/part.glb` and
   open the PNG.
3. If there are no grasps, or they are on the wrong faces, tune
   `grasp.antipodal_mesh.*` (commented in the app config) and rerun with
   `--config`.
4. To add it as a workpiece, follow `banana_scanned`: its folder in
   [`models/`](../../models/README.md), its start pose in
   `configs/lab_bb_01_objects/`, and its entries in the root `BUILD`,
   `tests/unit/BUILD` and `tests/unit/test_mesh_workpieces.py`.
