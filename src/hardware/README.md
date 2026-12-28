# Hardware Abstraction Layer (`src/hardware/`)

Stateless hardware adapters that translate high-level robotic manipulation,
gripping, machine tool I/O, and 3D perception actions into Intrinsic SBL skill
nodes (`bt.Task` / `bt.Sequence`).

## Modules & Adapters

| Module | Abstract Interface | Concrete Implementation(s) | SBL Skills Wrapped |
| :--- | :--- | :--- | :--- |
| [`robot.py`](robot.py) | — | `Robot` | Delegates collision-free arm moves to `MotionBackendInterface`; directly wraps `move_to_contact`, `attach_object_to_robot`, `detach_object` |
| [`motion_backend.py`](motion_backend.py) | `MotionBackendInterface` | `DefaultMotionBackend` | `move_robot` (`JOINT`, `LINEAR`, `ANY`, `RelativePoseEquality`, `RotationCone`) |
| [`motion_backend_factory.py`](motion_backend_factory.py) | — | `create_motion_backend` factory | Maps a `MotionPlannerType` to a backend instance: `DefaultMotionBackend` for `intrinsic`, `MoveItTwoStageMotionBackend` ([`third_party/intrinsic_moveit/`](../../third_party/intrinsic_moveit/README.md)) for `moveit`. |
| [`gripper.py`](gripper.py) | `GripperInterface` | `RobotiqGripper`, `DioGripper` | `gripper_cmd_skill` (metric finger joint position), `dio_set_output` (solenoid/relay pins) |
| [`machine.py`](machine.py) | `CncMachineInterface` | `DioCncMachine` | `dio_set_output`, `dio_wait_for_input` / `dio_read_input`, `enable_gripper`, `control_pinch_gripper`, `update_world` (belief-world door/vise joint synchronization) |
| [`vision.py`](vision.py) | `VisionInterface` | `OrbbecVision` | `capture_images`, `estimate_pose_multi_view` (FoundationPose), `bt.PythonScript` dynamic frame calculation wrapped in `bt.Retry` |
| [`grasping.py`](grasping.py) | `GraspPlannerInterface` | `MoveItGraspPlanner` ([`third_party/intrinsic_moveit/`](../../third_party/intrinsic_moveit/README.md)) | Contract only; an implementation contributes the task that writes planned `grasp` / `pre_grasp` frames. |
| [`grasp_planners.py`](grasp_planners.py) | — | `create_grasp_planner` factory | Maps a `GraspPlannerType` to a planner instance: `None` for `cuboid_center` (the perception pipeline emits that grasp itself), `MoveItGraspPlanner` for `moveit`. |

## Adapter Design Rules

* **No Robot Interface**: `Robot` serves any ICON-controlled arm (UR, KUKA,
  FANUC, etc.) because robot-specific details come from the world (kinematics,
  named joint configurations) and `RobotConfig` (arm part and tool frame names).
  Collision-free motion planning is decoupled through `MotionBackendInterface`
  (defaulting to `DefaultMotionBackend` on `move_robot`), while `move_to_contact`,
  `attach_object_to_robot`, and `detach_object` remain directly on `Robot`.
* **Scoped Configuration Dataclasses**: Every adapter constructor accepts the
  connected `solution` handle and its scoped configuration dataclass
  (`RobotConfig`, `GripperConfig`, `MachineConfig`, `VisionConfig`).
* **Capability-Filtered ADIO Binding**: `DioGripper` and `DioCncMachine` resolve
  optional ADIO device handles via `resolve_adio_resource()` so skills only bind
  explicit resources advertising `Icon2AdioPart`.
* **Belief-World Joint Synchronization**: When `DioCncMachine` commands door or
  vise digital outputs, it appends an `update_world` task updating the
  corresponding scene object joint positions (`cnc_enclosure`,
  `schunk_egp_64nnb`) so collision checking reflects the physical state.
* **One-Way Third-Party Backend Dependencies**: `grasping.py` and
  `motion_backend.py` hold only the `GraspPlannerInterface` and
  `MotionBackendInterface` contracts and never import third-party backends, so
  out-of-tree integrations can implement them without OMTS depending back on
  those integrations. `grasp_planners.py` and `motion_backend_factory.py` are the only
  first-party modules that depend on `third_party/intrinsic_moveit` (enforced by
  that package's Bazel visibility), which is why `src/hardware/__init__.py`
  re-exports the interfaces but neither factory: importing `src.hardware` never
  pulls in MoveIt.
* **Single Owner of the Grasp Frames**: `OrbbecVision.build_perception_and_spawn_task`
  takes `publish_grasp_frames`. When a grasp planner is selected it is `False`,
  so the perception script still updates the workpiece pose and enforces
  `min_safe_z` but leaves `grasp` / `pre_grasp` to the planner.
