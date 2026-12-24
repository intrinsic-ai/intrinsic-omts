# OMTS Application Package (`src/`)

Main Python package for the Open Machine Tending Solution (`//src:omts_app`).
Connects to a deployed Intrinsic Core solution over gRPC, loads a
typed cell YAML configuration, assembles a single Behavior Tree, and executes
the machine tending cycle via `solution.executive.run(tree)`.

## Package Structure

| Directory / File | Description |
| :--- | :--- |
| [`main.py`](main.py) | CLI entrypoint (`//src:omts_app`) and pipeline runner (`run_machine_tending_pipeline`). |
| [`core/`](core/) | Domain models (`Workpiece`, `Tray`, `WorkcellState`), enums (`SimulationMode`, `InfeedMode`), infeed strategies, and strict YAML configuration schema (`AppConfig`). |
| [`behaviors/`](behaviors/) | Composable Behavior Tree subtrees (`pick`, `load_machine`, `machining`, `unload_machine`, `return_infeed`), reusable motion primitives, and master cycle builder (`machine_tending_bt.py`). |
| [`hardware/`](hardware/) | Stateless hardware adapters wrapping SBL skills (`Robot`, `RobotiqGripper`, `DioGripper`, `DioCncMachine`, `OrbbecVision`), plus `GraspPlannerInterface` / `create_grasp_planner` and `MotionBackendInterface` / `create_motion_backend` extension points. |
| [`grasping/`](grasping/) | Top-down grasp candidates from a workpiece mesh for the simulation-only `antipodal_mesh` grasp planner. |
| [`skills/`](skills/) | OMTS's own skills: `antipodal_mesh_plan_grasp` checks mesh grasp candidates with Core's motion planner and writes grasp frames, and `execute_geometric_trajectory` smooths, time-parameterizes (TOPP-RA), collision-checks, and executes geometric joint paths on ICON. |
| [`utils/`](utils/) | Runtime helpers: AST script loader (`load_python_script`), in-tree dynamic grasp frame calculator (`dynamic_frame_calculator.py`), kinematics/world utilities, and execution mode mapping. |

## Running the Application

```bash
# Run with default OMTS cell configuration (UR5e + CNC enclosure + vise)
bazel run //src:omts_app -- \
  --address=localhost:17080 \
  --config=configs/omts/app_config.yaml

# Run with Lab BB-01 cell configuration (UR3e, no CNC machine)
bazel run //src:omts_app -- \
  --address=localhost:17080 \
  --config=configs/lab_bb_01/app_config.yaml

# Override cycle count or executive simulation mode
bazel run //src:omts_app -- \
  --address=localhost:17080 \
  --config=configs/omts/app_config.yaml \
  --num_cycles=3 \
  --simulation_mode=fast_preview

# Override the 'grasp' or 'motion' config section's backend for this run (see
# third_party/intrinsic_moveit/README.md for configuration and sideloading).
bazel run //src:omts_app -- \
  --address=localhost:17080 \
  --config=configs/omts/app_config.yaml \
  --grasp_planner=moveit \
  --motion_planner=moveit
```

```bash
# Plan Hand-E grasps on the workpiece mesh (simulation only, Lab BB-01).
bazel run //src:omts_app -- \
  --address=localhost:17080 \
  --config=configs/lab_bb_01/app_config.yaml \
  --grasp_planner=antipodal_mesh
```

See [`grasping/README.md`](grasping/README.md) for the antipodal mesh planner and its
banana and bracket demo workpieces.
