# Open Machine Tending Solution (OMTS)

[![CI](https://github.com/intrinsic-ai/intrinsic-omts/actions/workflows/ci.yml/badge.svg)](https://github.com/intrinsic-ai/intrinsic-omts/actions/workflows/ci.yml) [![Tests](https://img.shields.io/badge/tests-passing-brightgreen)](https://github.com/intrinsic-ai/intrinsic-omts/actions/workflows/ci.yml) [![Python](https://img.shields.io/badge/python-3.11-blue.svg?logo=python&logoColor=white)](https://www.python.org/) [![License](https://img.shields.io/badge/license-Apache%202.0-blue.svg)](LICENSE) [![Documentation](https://img.shields.io/badge/Intrinsic%20developer%20community-Join%20us-blue.svg)](https://developer.intrinsic.ai) [![ROS2 Compatibility](https://img.shields.io/badge/ROS2_Compatible-brightgreen.svg)](https://www.ros.org/) [![Dependabot](https://img.shields.io/badge/dependabot-enabled-025e8c.svg?logo=dependabot&logoColor=white)](.github/workflows/dependabot.yml)

The Open Machine Tending Solution (OMTS) is an open-source reference application for automated machine tending built on [Intrinsic Core™](https://github.com/intrinsic-ai/intrinsic-core) and compatible with ROS to jump-start the development of industrial applications.

<p align="center">
  <img src="docs/omts.gif" alt="OMTS in RViz" />
</p>

- A functional baseline for a real-world machine shop use case that delivers pre-configured assets, skills, a native digital twin ready to use out of the box.
- Easily customize solutions with hardware-agnostic robot control, making it easy to swap arms, grippers, and sensors without rewriting application code.
- Built-in compatibility with NVIDIA FoundationPose®, providing accurate 6-DoF pose estimation of parts without custom vision pipeline wrappers.
- An open, modular template built for seamless customization across adjacent manufacturing tasks and collaborative open-source contribution.

---

## Installation and setup

See the [Getting Started guide](https://github.com/intrinsic-ai/intrinsic-core/tree/main/developer_resources/learn/tutorials/getting_started.md) for full installation and setup instructions.

---

## High level OMTS architecture

<p align="center">
  <img src="docs/intrinsic_omts_architecture.svg" alt="High Level OMTS Architecture" />
</p>

See [Architecture.md](docs/ARCHITECTURE.md) for more details.

### Components represented in the architecture

#### Behavior tree
The top-level task orchestration engine. Built using the Solution Building Library (SBL), it executes modular behavior trees to coordinate skills, logic branching, and error handling. By decoupling high-level sequence coordination from underlying motion and perception algorithms, it allows developers to modify process logic and recovery routines without touching low-level driver or controller code.

#### Skills and services
- **`move_robot`**: Encapsulates constraint-aware motion planning and real-time control to automatically generate collision-free paths and stream optimized trajectories directly to the robot controller, ensuring smooth, deterministic execution without manual waypoint engineering.
- **`execute_geometric_trajectory`**: Time-parameterizes a geometric joint path with B-spline fitting and TOPP-RA subject to ICON application limits, checks the smoothed trajectory for collisions against the [Object World](https://github.com/intrinsic-ai/intrinsic-core/blob/main/developer_resources/learn/platform_introduction/world_concepts.md) (Intrinsic Core's runtime 3D scene model of robot links, frames, and obstacles), and executes the trajectory on ICON (used by `--motion_planner=moveit`).
- **`move_to_contact`**: Leverages real-time force/torque feedback to drive compliant, guarded approach motions, automatically arresting or adapting trajectory upon physical contact to ensure safe, damage-free part localization and seating.
- **`estimate_pose`**: Executes GPU-accelerated 6-DoF pose estimation via NVIDIA FoundationPose® to determine accurate workpiece position and orientation directly from camera feeds, enabling robust grasp planning without rigid physical fixturing.
- **`hand_e_gripper_cmd_skill`**: Skill to control the Robotiq Hand-E gripper.
- **`dio_set_output`**: Toggles digital outputs on the I/O controller to automate external hardware signals, such as commanding the CNC machine door to open/close and actuating the vise clamp.

---

## Documentation and resources

- [Architecture & System Design](https://github.com/intrinsic-ai/intrinsic-omts/blob/main/docs/ARCHITECTURE.md): SBL abstractions, behavior tree lifecycle, infeed strategy pattern, and domain models.
- [Extending Hardware & Real I/O](src/hardware/README.md): Guide for connecting real Robotiq grippers, pneumatic vises, CNC machine door interlocks, and 3D perception tracking.
- [Developer Playbook & Operations](tools/README.md): Bazel execution, unit tests, diagnostic tools (`inspect_world`, `apply_scene_updates`, `move_to_frame`), and troubleshooting gotchas.
- [Tutorials](https://github.com/intrinsic-ai/intrinsic-core/tree/main/developer_resources/learn/tutorials): Step-by-step guides to get started, customize physical layouts, visualize the robot, and more.
- [Glossary](https://github.com/intrinsic-ai/intrinsic-core/blob/main/developer_resources/learn/glossary/general_terms.md): Technical definitions of Intrinsic Core and OMTS.
- [Intrinsic developer community](https://developer.intrinsic.ai/): Guides, tutorials, a community forum to ask questions, share projects, and get support, and be the first to hear about new tools and features.

---

## Implementation details

### 1. Solution architecture and execution pipeline

OMTS orchestrates a complete perception-to-manipulation machine tending cycle inside a single SBL `BehaviorTree` wrapped in `bt.Loop` for single-cycle, multi-cycle, or continuous operation. It features a dual-infeed strategy supporting either Vision-Guided Pick (random part placement via 3D camera pose estimation) or Blind Grid Pick (deterministic pallet slot math):

```mermaid
flowchart TD
    subgraph INFEED["1. Infeed Pick (src/behaviors/pick.py)"]
        A1["Open CNC Door & Vise (DIO + update_world)"] --> A2["Move to view frame (move_robot)"]
        A2 --> A3["Capture RGB-D & Estimate 6D Pose (FoundationPose)"]
        A3 --> A4["Update root/pre_grasp & root/grasp (PythonScript)"]
        A4 --> A5["Open Gripper & Move to root/pre_grasp"]
        A5 --> A6["Compliant Touchdown (+Z tool) & 3 cm Retract (-Z tool)"]
        A6 --> A7["Grasp Part, Attach to Gripper & Retract to root/pre_grasp"]
    end

    subgraph CNC_LOAD["2. Load Machine (src/behaviors/load_machine.py)"]
        B1["Ensure Door & Vise Open"] --> B2["Approach Machine Entry & Vise"]
        B2 --> B3["Compliant Seat into Vise (+Z tool)"]
        B3 --> B4["Clamp Vise, Release & Detach Part"]
        B4 --> B5["Linear Retract out of Enclosure"]
    end

    subgraph MACHINING["3. Machining Handshake (src/behaviors/machining.py)"]
        C1["Move Arm to Safe Standby (machine_approach)"] --> C2["Close CNC Door (DIO + update_world)"]
        C2 --> C3["Pulse Cycle Start & Wait for Completion"]
    end

    subgraph CNC_UNLOAD["4. Unload Machine (src/behaviors/unload_machine.py)"]
        D1["Open CNC Door & Vise"] --> D2["Approach Machine Entry & Machined Part"]
        D2 --> D3["Compliant Touchdown (+Z tool) & 3 cm Retract (-Z tool)"]
        D3 --> D4["Grasp Part, Attach to Gripper & 3 cm Lift (-Z tool)"]
        D4 --> D5["Linear Retract out of Enclosure"]
    end

    subgraph OUTFEED["5. Return to Infeed (src/behaviors/return_infeed.py)"]
        E1["Approach Infeed Placement Frame"] --> E2["Compliant Touchdown to Table (+Z tool)"]
        E2 --> E3["Release, Detach Part & Return to view Frame"]
    end

    INFEED --> CNC_LOAD --> MACHINING --> CNC_UNLOAD --> OUTFEED
```

### 2. Architecture and SBL abstractions

OMTS adheres to clean separation of concerns:

- **Domain Models ([`src/core/`](src/core/))**: Represents manufacturing state (`Workpiece`, `PartState`, `TraySlot`, `WorkcellState`) independently from robot kinematics.
- **Hardware Adapters ([`src/hardware/`](src/hardware/))**: Stateless adapters that build SBL skill tasks. `Robot` is a single class for any ICON-controlled arm because the motion and attachment skills it wraps are vendor-neutral; grippers, the CNC machine, and the camera have interfaces with device-specific implementations.
- **Infeed Strategy Pattern ([`src/core/infeed.py`](src/core/infeed.py))**: Encapsulates part acquisition logic:
  - `PerceptionInfeed`: Uses camera + pose estimation for unstructured / random part placement.
  - `GridInfeed`: Uses mathematical row/column indexing for structured tray pallets.
- **Composable Behavior Trees ([`src/behaviors/`](src/behaviors/))**: Modular factory functions returning standard `bt.Node` / `bt.SubTree` building blocks.

### 3. Prerequisites and workspace setup

#### Hardware requirements

- **CPU**: x86-64 architecture (ARM architectures are currently unsupported).
- **GPU**: Integrated graphics minimum (dedicated NVIDIA RTX 3060/4060+ strongly
  recommended for ML/vision workloads).
- **RAM**: 32 GiB DDR4/DDR5 minimum (64 GiB recommended). Note: Build times may
  be impacted if attempting to compile changes at minimum specs while having a
  solution actively running.
- **Storage**: 1 TB NVMe SSD (minimum 100 GB dedicated free space).
- **Networking**: 2–3 Gigabit Ethernet ports (Port 1: LAN/Internet; Port 2:
  Real-time Robot Controller; Optional Port 3: PoE Camera switch).

#### GitHub release artifacts

During the build, Bazel automatically downloads the following prebuilt bundles
from GitHub Releases (configured in [`MODULE.bazel`](MODULE.bazel)):

- `flowstate_ros_bridge.bundle.tar`: Prebuilt service of
  [`flowstate_ros_bridge`](https://github.com/intrinsic-ai/sdk-ros/tree/main/flowstate_ros_bridge).
- `hand_e_gripper_service.bundle.tar`: Prebuilt Robotiq Hand-E ROS driver
  service.
- `hand_e_gripper_cmd_skill.bundle.tar`: Prebuilt Robotiq Hand-E control skill.
- `orbbec_gemini_driver.bundle.tar`: Prebuilt driver service of
  [`flowstate_orbbec`](https://github.com/intrinsic-ai/intrinsic-ros-camera-drivers/tree/main/flowstate_orbbec).
- `moveit_planning_service.bundle.tar`: Prebuilt MoveIt 2 & MoveIt Task
  Constructor planning service (`ai.intrinsic.moveit_planning_service`) from
  [`intrinsic-ai/intrinsic-moveit`](https://github.com/intrinsic-ai/intrinsic-moveit),
  started automatically by `//:omts_solution` for both `omts` and `lab_bb_01`.
- `moveit_plan_grasp_skill.bundle.tar`: Prebuilt MoveIt grasp planning skill
  (`ai.intrinsic.moveit_plan_grasp_skill`) from
  [`intrinsic-ai/intrinsic-moveit`](https://github.com/intrinsic-ai/intrinsic-moveit).
  Installed alongside `moveit_planning_service` so that `--grasp_planner=moveit`
  works out of the box — see
  [§8 Optional integrations](#8-optional-integrations). MoveIt motion planning
  (`--motion_planner=moveit`) additionally requires sideloading
  `moveit_plan_motion_skill.bundle.tar` and an updated
  `moveit_planning_service.bundle.tar` until the next `intrinsic-moveit`
  release.

### 4. Build and run instructions

#### 4.1. Build NVIDIA Pose Estimator model `DataAssets` (one-time build)

The three perception model `DataAssets` (`foundationpose_models`,
`foundationstereo_models`, and `sam3_models`) are tagged `manual` in
`@intrinsic-core` and are not built by `//:omts_solution`. Build the bundles
once on the host before installing them onto the deployed cluster (see the
[`nvidia_pose_estimator` README in `intrinsic-core`](https://github.com/intrinsic-ai/intrinsic-core/blob/main/intrinsic_perception/intrinsic/perception/service/nvidia_pose_estimator/README.md)
for architecture, TensorRT engine caching, and licensing details):

```bash
# 1. Accept the Meta SAM License on https://huggingface.co/facebook/sam3,
#    authenticate (`hf auth login`), and export the SAM 3 ONNX weights:
bazel fetch @intrinsic-core//intrinsic_perception/intrinsic/perception/service/nvidia_pose_estimator:sam3_model_data_asset
"$(bazel info output_base)/external/intrinsic-core+/intrinsic_perception/intrinsic/perception/service/nvidia_pose_estimator/scripts/prepare_sam3_models.sh" \
  --output-dir "${HOME}/.cache/intrinsic/nvidia_pose_estimator_models"

# 2. Build the three model DataAsset bundles (.bazelrc already sets
#    build_full_image=True and download_weights=True):
bazel build \
  --repo_env=NVIDIA_POSE_ESTIMATOR_MODELS_DIR="${HOME}/.cache/intrinsic/nvidia_pose_estimator_models" \
  @intrinsic-core//intrinsic_perception/intrinsic/perception/service/nvidia_pose_estimator:foundationpose_model_data_asset \
  @intrinsic-core//intrinsic_perception/intrinsic/perception/service/nvidia_pose_estimator:foundationstereo_model_data_asset \
  @intrinsic-core//intrinsic_perception/intrinsic/perception/service/nvidia_pose_estimator:sam3_model_data_asset
```

#### 4.2. Deploy the workcell solution

Build and launch the ICON controller, hardware modules, perception services, and
simulator. By default, `//:omts_solution` deploys in `real` mode
(`default_operation_mode = "real"` in [`BUILD`](BUILD)). Pass
`--operation_mode=sim` after `--` to run in simulation (Gazebo physics and
simulated 3D camera renders):

```bash
# Deploy default OMTS cell (UR5e + CNC enclosure + Schunk vise) in simulation:
bazel run //:omts_solution -c opt -- \
  --address=localhost:17080 \
  --operation_mode=sim

# Deploy Lab BB-01 cell (UR3e + CAW enclosure, no CNC machine) in simulation:
bazel run //:omts_solution -c opt --//:setup=lab_bb_01 -- \
  --address=localhost:17080 \
  --operation_mode=sim

# Deploy on physical hardware (defaults to --operation_mode=real):
bazel run //:omts_solution -c opt -- --address=localhost:17080
bazel run //:omts_solution -c opt --//:setup=lab_bb_01 -- --address=localhost:17080
```

> [!NOTE]
> Deploying without `--operation_mode=sim` starts the solution in `real` mode,
> where ICON requires a real-time kernel and physical robot connection (failing
> with `no healthy upstream` otherwise) and Gazebo runs as a no-op stub. When
> switching a running cluster between `real` and `sim`, stop the active solution
> first (`inctl solution stop --address=localhost:17080`).

#### 4.3. Install model `DataAssets` and recreate `nvidia_pose_estimator_service`

Install the three prebuilt model `DataAssets` onto the running solution and
recreate `nvidia_pose_estimator_service` so it binds the newly installed assets.

> [!IMPORTANT]
> This step **must** be run **after** deploying `//:omts_solution` (running
> `inctl asset install` before a solution is deployed will fail) and must be
> repeated every time after stopping the solution (`inctl solution stop`).

```bash
# Install the three model DataAssets onto the deployed solution:
inctl asset install --address=localhost:17080 \
  bazel-bin/external/intrinsic-core+/intrinsic_perception/intrinsic/perception/service/nvidia_pose_estimator/foundationpose_model_data_asset.bundle.tar
inctl asset install --address=localhost:17080 \
  bazel-bin/external/intrinsic-core+/intrinsic_perception/intrinsic/perception/service/nvidia_pose_estimator/foundationstereo_model_data_asset.bundle.tar
inctl asset install --address=localhost:17080 \
  bazel-bin/external/intrinsic-core+/intrinsic_perception/intrinsic/perception/service/nvidia_pose_estimator/sam3_model_data_asset.bundle.tar

# Recreate the service instance so it binds the newly installed model assets:
inctl service delete --address=localhost:17080 nvidia_pose_estimator_service || true
inctl service add --address=localhost:17080 ai.intrinsic.nvidia_pose_estimator_service
```

#### 4.4. Register and verify workpiece pose estimator (required before running `omts_app`)

Register and optionally verify the OMTS workpiece pose estimator using the CLI
tools from `@intrinsic-core`:

```bash
# Register the text-prompted pose estimator for the raw stock workpiece
# (if already registered and changing thresholds, uninstall it first via:
#  inctl asset uninstall ai.intrinsic.raw_stock_2x3x5_estimator_text --address=localhost:17080):
bazel run -c opt @intrinsic-core//intrinsic_perception/intrinsic/perception/service/tools:register_using_ioc_train_service -- \
  --address="localhost:17080" \
  --scene_object_id="ai.intrinsic.raw_stock_2x3x5" \
  --pose_estimator_id="ai.intrinsic.raw_stock_2x3x5_estimator_text" \
  --confidence_threshold=0.5 \
  --visibility_threshold=0.5 \
  --text_prompt="block"

# Optionally verify pose detection directly against the live camera feed
# (wait 1-2 minutes after recreating the service / registering so model weights
# finish loading on the GPU, otherwise the service will report unavailable):
bazel run @intrinsic-core//intrinsic_perception/intrinsic/perception/service/tools:run_pose_estimation -- \
  --address="localhost:17080" \
  --service_name="nvidia_pose_estimator_service" \
  --cameras="orbbec_camera:1,4" \
  --pose_estimator_id="ai.intrinsic.raw_stock_2x3x5_estimator_text"
```

#### 4.5. Run the OMTS application

Connect to the running deployment and execute the machine tending Behavior Tree:

```bash
# Run with default OMTS cell configuration:
bazel run //src:omts_app -- \
  --address=localhost:17080 \
  --config="configs/omts/app_config.yaml"

# Run with Lab BB-01 cell configuration:
bazel run //src:omts_app -- \
  --address=localhost:17080 \
  --config="configs/lab_bb_01/app_config.yaml"

# Override cycle count (e.g. 3 cycles, or 0 for continuous loop) and execution mode:
bazel run //src:omts_app -- \
  --address=localhost:17080 \
  --config="configs/omts/app_config.yaml" \
  --num_cycles=3 \
  --simulation_mode=fast_preview

# Optional: use MoveIt for grasp planning instead of the built-in heuristic (see §8):
bazel run //src:omts_app -- \
  --address=localhost:17080 \
  --config="configs/omts/app_config.yaml" \
  --grasp_planner=moveit

# Optional: use MoveIt for motion planning instead of the built-in move_robot skill (see §8):
bazel run //src:omts_app -- \
  --address=localhost:17080 \
  --config="configs/omts/app_config.yaml" \
  --motion_planner=moveit
```

> [!TIP]
> `--simulation_mode` on `//src:omts_app` controls the SBL Executive preview
> mode (`reality`, `preview`, `fast_preview`), not the cluster deployment mode.
> When the solution is deployed with `--operation_mode=sim`, leave
> `--simulation_mode` at its default (`reality`) so the Behavior Tree executes
> against Gazebo and the simulated camera; use `preview` or `fast_preview` only
> for kinematic trajectory previews in the Belief World without stepping Gazebo.

The grasp planner defaults to `cuboid_center`, which derives a top-down grasp
from the pose estimate and needs no extra services. `--grasp_planner` overrides
the `grasp.planner` field in `app_config.yaml` for a single run; set that field
instead to make the choice permanent for a cell. Similarly, the motion planner
defaults to `intrinsic` (`ai.intrinsic.move_robot`), and `--motion_planner`
overrides `motion.planner` for a single run. The `grasp.moveit_*` and `motion`
tuning fields only apply when the corresponding `moveit` backend is selected.

### 5. Testing and developer tools

#### Unit tests

Run the hermetic unit test suite offline (no running cluster or physical
hardware required):

```bash
bazel test //tests/...
```

#### Operational and diagnostic CLI tools

See [`tools/README.md`](tools/README.md) for the full reference. Common commands:

```bash
# Inspect live world kinematic tree, frames, and joint states:
bazel run //tools/world:inspect_world -- --address=localhost:17080

# Interactive robot jogging:
bazel run //tools/jogging:jog_interactive -- --instance=icon --host=localhost --port=17080

# Move robot tool to a named scene frame:
bazel run //tools/jogging:move_to_frame -- --address=localhost:17080 --frame=view --motion_type=ANY

# Teach & persist current tool pose to scene.updates.pbtxt:
bazel run //tools/jogging:store_frame -- view --address=localhost:17080

# Control gripper (Robotiq or DIO):
bazel run //tools/gripper:control_gripper -- --address=localhost:17080 --action=open

# Control CNC machine doors, vise, and cycle signals:
bazel run //tools/machine:control_machine -- --address=localhost:17080 --action=open_door
```

### 6. Code quality and formatting

OMTS enforces formatting and linting checks on all pull requests via GitHub
Actions CI (`line-length = 80`, `indent-width = 2`):

```bash
# Auto-format Bazel (buildifier) and Python/Markdown (ruff) files:
./tools/format.sh

# Run CI lint and format verification checks locally:
./tools/lint.sh
```

### 7. Licensing information for NVIDIA FoundationPose®

OMTS uses **NVIDIA FoundationPose®**, **NVIDIA FoundationStereo**, and **Meta
SAM 3** via `nvidia_pose_estimator_service` from
[Intrinsic Core](https://github.com/intrinsic-ai/intrinsic-core) for RGB-D 6-DoF
pose estimation. Model weights for FoundationPose and FoundationStereo (governed
by the
[NVIDIA Open Model License](https://www.nvidia.com/en-us/agreements/enterprise-software/nvidia-open-model-license/))
and SAM 3 (governed by the
[Meta SAM License](https://huggingface.co/facebook/sam3)) are not distributed in
this repository; they are fetched or exported directly from their respective
providers when building the perception model `DataAssets`. See the upstream
[`nvidia_pose_estimator` README in `intrinsic-core`](https://github.com/intrinsic-ai/intrinsic-core/blob/main/intrinsic_perception/intrinsic/perception/service/nvidia_pose_estimator/README.md)
for full build and licensing details.

---

## 8. Optional integrations

MoveIt grasp planning is an opt-in alternative to the built-in `cuboid_center`
grasp heuristic, supporting both `omts` (`robot_config: "omts"`) and
`lab_bb_01` (`robot_config: "lab_bb_01"`). `//:omts_solution` automatically
deploys `ai.intrinsic.moveit_planning_service` and
`ai.intrinsic.moveit_plan_grasp_skill` (pinned to `v0.1.0`), so MoveIt grasp
planning works out of the box. You can also run the standalone
`moveit_plan_grasp_and_move` CLI tool alongside it to bring up and debug grasp
candidates outside a production cycle.

MoveIt motion planning is an opt-in alternative to the built-in `intrinsic`
(`move_robot`) motion planner, also supporting both `omts` and `lab_bb_01`.
`//:omts_solution` ships `ai.intrinsic.execute_geometric_trajectory`, while
using `--motion_planner=moveit` additionally requires sideloading
`moveit_plan_motion_skill.bundle.tar` and an updated
`moveit_planning_service.bundle.tar` until the next `intrinsic-moveit` release.

The integration code is third-party and lives under
[`third_party/intrinsic_moveit/`](third_party/intrinsic_moveit/README.md).
Two flags toggle from the default backends to MoveIt:

- **MoveIt grasp planning**: `bazel run //src:omts_app -- --grasp_planner=moveit`
  (or `grasp: {planner: "moveit"}` in `app_config.yaml`).
- **MoveIt motion planning**: `bazel run //src:omts_app -- --motion_planner=moveit`
  (or `motion: {planner: "moveit"}` in `app_config.yaml`).

See [`third_party/intrinsic_moveit/README.md`](third_party/intrinsic_moveit/README.md)
for architecture details, sideloading steps, configuration, RViz visualization,
and troubleshooting.

---

## Contributing and community

Contributions are welcome! Please review:

* [CONTRIBUTING.md](CONTRIBUTING.md): Details on signing the Google Contributor License Agreement (CLA), community guidelines, C++20 coding standards, and pull request workflows.
* [SECURITY.md](SECURITY.md): Instructions for reporting security vulnerabilities.

---

## License

This project is licensed under the [Apache 2.0 License](LICENSE).

---

**Disclaimer**: This is not an officially supported Google product.

---

### Trademark notice

"Intrinsic" and "Intrinsic Core" are trademarks of Intrinsic Innovation LLC. See [TRADEMARK.md](TRADEMARK.md) for usage guidelines.
