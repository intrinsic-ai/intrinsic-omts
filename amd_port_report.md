# Open Machine Tending Solution on AMD GPUs: summary of the port

The GPU work of the Open Machine Tending Solution (OMTS), pose estimation and
the camera rendering of the simulator, is done by services of Intrinsic Core.
Their port to AMD graphics processors (GPUs) is in the branch
`AMD_acceleration` of Intrinsic Core and is described in `amd_port_report.md`
at the root of that repository.

This branch holds what was added here to run, measure and show the demo on an
AMD workstation: 21 files, 12 of them new and 9 changed. The default
configuration `configs/omts/app_config.yaml` is unchanged.

**Every file name in this report is a link.** It opens the history of that
file on this branch: the list of commits that touched it. Click a commit
there to see what it changed. For a file that existed before, the commits of
this branch are the ones at the top.

## Why

Two things were needed to show what the AMD GPU does in the demo. The first is
a cycle that does not use it: a pick without the camera needs no pose
estimation, so it shows the cell on the processor alone, next to the
vision-guided cycle. The second is evidence: a script that measures a cycle,
and one that records it on a machine without a display.

## What was changed

| Part | Files | What the branch adds |
|---|---|---|
| Pick without the camera | [`main.py`][`src/main.py`], [`pick.py`][`src/behaviors/pick.py`], [`vision.py`][`src/hardware/vision.py`], [`dynamic_frame_calculator.py`][`src/utils/dynamic_frame_calculator.py`], [`app_config_grid.yaml`][`configs/omts/app_config_grid.yaml`] | The setting `infeed_mode: grid`, which was refused before. The grasp frames are computed from the workpiece's pose in the world model instead of a pose estimate, by the same frame calculation. `app_config_grid.yaml` is the default cell in this mode. |
| Its test | [`test_config.py`][`tests/unit/test_config.py`], [`BUILD`][`tests/unit/BUILD`] | The existing test expected `grid` to be refused. It now expects the grid strategy, and an unknown mode to be refused. |
| Measurement | [`capture_run.sh`][`tools/benchmark/capture_run.sh`] | Resets the scene, runs a number of cycles and records once a second the GPU load, power and memory (read with AMD's `amd-smi`), the host's processor load and memory, and the usage of each pod. Writes a summary table. |
| Recording | [`record_cycle.sh`][`tools/viz/record_cycle.sh`], [`marker_relay.py`][`tools/viz/marker_relay.py`], [`glb_fixups.py`][`tools/viz/glb_fixups.py`], [`omts.rviz`][`tools/viz/omts.rviz`], [`README.md`][`tools/viz/README.md`] | `record_cycle.sh` records a cycle of a deployed simulation into an MP4 on a machine without a display. A relay makes the workcell meshes displayable in RViz, the ROS visualizer, on ROS 2 Jazzy. |
| Recordings | [`omts_cycle_amd_workstation.mp4`][`docs/omts_cycle_amd_workstation.mp4`], [`..._5x.mp4`][`docs/omts_cycle_amd_workstation_5x.mp4`], [`omts_vision_cycle_amd_igpu.mp4`][`docs/omts_vision_cycle_amd_igpu.mp4`], [`..._5x.mp4`][`docs/omts_vision_cycle_amd_igpu_5x.mp4`] | One cycle in grid mode and one vision-guided cycle with the pose estimation on the AMD GPU, each in real time and as a 5x time-lapse. |
| Choice of the GPU vendor | [`.bazelrc`], [`README.md`] | The named setting `--config=amd`, which sets Intrinsic Core's build flag `gpu_backend` to `hip`. The build and run steps of the README are worded for both GPU vendors, say what an AMD GPU needs in addition, and name the recording script. |
| Housekeeping | [`.gitignore`], [`amd_port_report.md`] | Ignores `__pycache__/`. This report. |

## Where to start reading

1. [`src/main.py`]: `infeed_mode: grid` is accepted and described as a tray
   with one slot at the pre-grasp frame of the scene.
2. [`src/behaviors/pick.py`]: the pick gets a branch for the mode without the
   camera.
3. [`src/hardware/vision.py`]: the task that computes the grasp frames is
   split, so that it can be fed from a pose estimate, as before, or from the
   workpiece's pose in the world model.
4. [`src/utils/dynamic_frame_calculator.py`]: the frame calculation accepts a
   pose that is not relative to a camera.
5. [`tests/unit/test_config.py`]: what the test now expects.

## Look closely at

- **The one change on the path of the default configuration.** In
  [`src/hardware/vision.py`] the vision-guided pick now calls the shared
  function `_frame_calc_task` with the values it used before.
- **An empty camera name has a meaning now.** In
  [`src/utils/dynamic_frame_calculator.py`] it says that the pose is already
  given in the parent frame. A camera name that is set and not found is still
  an error.
- **Grid mode trusts the world model.** The workpiece's pose is read when the
  behavior tree is built, not when the pick runs.

## How it was checked, and what was not

- The unit test `//tests/unit:test_config` passes (12 December 2026). It
  covers the choice of the mode in [`src/main.py`].
- One vision-guided cycle and one cycle in grid mode ran to the end in
  simulation on 26 November 2026, in 147 s and about 133 s. The recordings
  show them.
- One cycle in grid mode and one vision-guided cycle were recorded on
  16 December 2026 with [`tools/viz/record_cycle.sh`], with the two commands
  of the README's section 4.6. Both ended with "Execution successful", in
  146.2 s and 169.3 s including the application's start. The application and
  the recorder were those of this branch; the services in the cluster were
  the ones deployed on 27 November 2026. Other jobs were using the
  workstation at the same time.
- `--config=amd` sets the flag: a Bazel query of
  `@intrinsic-core//bazel:gpu_backend` gives `cuda` without the setting and
  `hip` with it (15 December 2026).

Not checked:

- The steps of the README as they are worded now. No build, deployment or
  cycle was run by hand with `--config=amd`; the install script passes the
  flag itself. Nothing was run on an NVIDIA GPU.
- A cycle with the gripper finger colliders of OMTS's current patch on the AMD
  GPU. The cycles of 26 November and of 16 December 2026 ran with services
  built before Intrinsic Core's branch had it.

- The new pick branch, the frame task fed from the world model and the empty
  camera name have no unit test. They ran in the recorded grid cycle.
- Of the unit tests, only `test_config` was run on this branch.
- Only single cycles. A second cycle in a row failed in simulation in both
  modes on 26 November 2026: the simulated gripper does not let go of the
  workpiece, so the part is not where the world model says.
- Everything ran in simulation, on one machine.

## Run, measure and record

Bring up the cluster from the Intrinsic Core checkout, with
`intrinsic_runtime/amd/recover_and_install.sh`. It deploys this solution in
simulation, built for the AMD GPU.

Run a vision-guided cycle, or a cycle in grid mode with
`configs/omts/app_config_grid.yaml`:

```
bazel run //src:omts_app -c opt \
  --override_module=intrinsic-core=<intrinsic-core checkout> \
  --override_module=intrinsic_apis=<intrinsic-core checkout>/intrinsic_apis -- \
  --address=localhost:17080 --config=configs/omts/app_config.yaml
```

Run one cycle and measure it:

```
tools/benchmark/capture_run.sh 1 configs/omts/app_config.yaml
```

Record one cycle in grid mode, or one vision-guided cycle (setup in
[`tools/viz/README.md`](tools/viz/README.md)):

```
tools/viz/record_cycle.sh omts_cycle.mp4
tools/viz/record_cycle.sh omts_vision_cycle.mp4 1 configs/omts/app_config.yaml
```

## Known limits

- `MODULE.bazel` pins an upstream Intrinsic Core commit (`INTRINSIC_CORE_COMMIT`)
  and, separately, the module `intrinsic_apis` from the same commit. A build
  for the AMD GPU therefore needs `--override_module=intrinsic-core=` with a
  checkout of Intrinsic Core's branch `AMD_acceleration` and
  `--override_module=intrinsic_apis=` with that checkout's `intrinsic_apis`
  directory.
- `--override_module` bypasses the patch that `MODULE.bazel` applies to the
  pinned Intrinsic Core, `bazel/patches/robotiq_hande_finger_colliders.patch`
  (primitive box colliders for the Hand-E fingers). Intrinsic Core's branch
  `AMD_acceleration` carries the same change in its gripper model. When the
  patch file changes, that model has to follow.
- Grid mode picks one workpiece at the pre-grasp frame of the scene and trusts
  the world model. `capture_run.sh` resets the scene before each run for this
  reason.
- `capture_run.sh` and `record_cycle.sh` take their directories from the
  variables `RUNS_DIR`, `CORE_OVERRIDE` and `RRI_PREFIX`. The defaults fit the
  development machine.
- `capture_run.sh` reads the GPU figures with `amd-smi` and leaves them out
  on a machine without it.

[`.bazelrc`]: /../../commits/AMD_acceleration/.bazelrc
[`.gitignore`]: /../../commits/AMD_acceleration/.gitignore
[`README.md`]: /../../commits/AMD_acceleration/README.md
[`amd_port_report.md`]: /../../commits/AMD_acceleration/amd_port_report.md
[`configs/omts/app_config_grid.yaml`]: /../../commits/AMD_acceleration/configs/omts/app_config_grid.yaml
[`docs/omts_cycle_amd_workstation.mp4`]: /../../commits/AMD_acceleration/docs/omts_cycle_amd_workstation.mp4
[`docs/omts_cycle_amd_workstation_5x.mp4`]: /../../commits/AMD_acceleration/docs/omts_cycle_amd_workstation_5x.mp4
[`docs/omts_vision_cycle_amd_igpu.mp4`]: /../../commits/AMD_acceleration/docs/omts_vision_cycle_amd_igpu.mp4
[`docs/omts_vision_cycle_amd_igpu_5x.mp4`]: /../../commits/AMD_acceleration/docs/omts_vision_cycle_amd_igpu_5x.mp4
[`src/behaviors/pick.py`]: /../../commits/AMD_acceleration/src/behaviors/pick.py
[`src/hardware/vision.py`]: /../../commits/AMD_acceleration/src/hardware/vision.py
[`src/main.py`]: /../../commits/AMD_acceleration/src/main.py
[`src/utils/dynamic_frame_calculator.py`]: /../../commits/AMD_acceleration/src/utils/dynamic_frame_calculator.py
[`tests/unit/BUILD`]: /../../commits/AMD_acceleration/tests/unit/BUILD
[`tests/unit/test_config.py`]: /../../commits/AMD_acceleration/tests/unit/test_config.py
[`tools/benchmark/capture_run.sh`]: /../../commits/AMD_acceleration/tools/benchmark/capture_run.sh
[`tools/viz/README.md`]: /../../commits/AMD_acceleration/tools/viz/README.md
[`tools/viz/glb_fixups.py`]: /../../commits/AMD_acceleration/tools/viz/glb_fixups.py
[`tools/viz/marker_relay.py`]: /../../commits/AMD_acceleration/tools/viz/marker_relay.py
[`tools/viz/omts.rviz`]: /../../commits/AMD_acceleration/tools/viz/omts.rviz
[`tools/viz/record_cycle.sh`]: /../../commits/AMD_acceleration/tools/viz/record_cycle.sh
