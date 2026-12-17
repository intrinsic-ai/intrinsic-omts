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

To build, deploy, run, and record a cycle of this solution, follow
[§4 Build and run instructions](#4-build-and-run-instructions) in order: §4.0
(cluster), §4.1 (build the model assets), §4.2 (deploy in simulation), §4.3
(install the model assets), §4.4 (pose estimator), §4.5 (run) and §4.6 (record a
video).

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
- **GPU**: Integrated graphics minimum. For ML/vision workloads use an NVIDIA
  GPU (dedicated RTX 3060/4060+ strongly recommended) or an AMD GPU (so far
  run only on the integrated Radeon 8060S of a Ryzen AI Max+ PRO 395); see
  [GPU vendor](#gpu-vendor-nvidia-or-amd).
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
  [§8 Optional integrations](#8-optional-integrations).

### 4. Build and run instructions

#### GPU vendor: NVIDIA or AMD

The GPU work of the solution, pose estimation and the simulator's camera
rendering, is done by services of Intrinsic Core that are built for one GPU
vendor. The steps below are the same for both vendors. Without further flags
they build for an NVIDIA GPU (CUDA and TensorRT). For an AMD GPU (HIP and
MIGraphX, AMD's counterparts of CUDA and TensorRT), add three flags to every
`bazel fetch`, `bazel build` and `bazel run` command of this section, before
the `--` where there is one:

```bash
--config=amd \
--override_module=intrinsic-core="${HOME}/GitHub/intrinsic-core" \
--override_module=intrinsic_apis="${HOME}/GitHub/intrinsic-core/intrinsic_apis"
```

For example, the deployment in simulation of §4.2 becomes:

```bash
bazel run //:omts_solution -c opt \
  --config=amd \
  --override_module=intrinsic-core="${HOME}/GitHub/intrinsic-core" \
  --override_module=intrinsic_apis="${HOME}/GitHub/intrinsic-core/intrinsic_apis" -- \
  --address=localhost:17080 \
  --operation_mode=sim
```

- `--config=amd` is defined in [`.bazelrc`](.bazelrc) and sets Intrinsic Core's
  build flag `gpu_backend` to `hip`. The same targets then yield the AMD
  variants of the pose estimator and the simulator, which request the GPU as
  `amd.com/gpu` instead of `nvidia.com/gpu`.
- `--override_module=intrinsic-core=` is needed because that flag exists only
  in the `AMD_acceleration` branch of Intrinsic Core, not in the commit pinned
  in [`MODULE.bazel`](MODULE.bazel). Point it at a checkout of that branch with
  Git LFS pulled. The override also bypasses the patch that `MODULE.bazel`
  applies to the pinned commit
  ([`robotiq_hande_finger_colliders.patch`](bazel/patches/robotiq_hande_finger_colliders.patch));
  that branch contains the same change, so both builds use the same gripper
  model.
- `--override_module=intrinsic_apis=` points at the `intrinsic_apis` directory of
  the same checkout. `MODULE.bazel` pins that module separately, and a
  different version than the checkout makes proto targets such as
  `geometry_service_py_pb2` missing at analysis.
- The AMD build needs ROCm 10.2 (AMD's GPU software) on the build machine and,
  on the cluster, a Kubernetes device plugin that offers the GPU as
  `amd.com/gpu`.

[`amd_port_report.md`](amd_port_report.md) says what was run on an AMD GPU and
what was not, and names the script that brings up the whole cluster on an AMD
workstation.

#### 4.0. Bring up the cluster (before every other step)

Every command in §4.1 to §4.6 talks to the cluster gateway at
`localhost:17080`. Check it first:

```bash
systemctl is-active k3s            # must print "active"
kubectl get nodes                  # the node must be "Ready"
curl -s -m 5 localhost:17080/healthz; echo "curl exit: $?"   # exit 0 when the gateway answers
inctl asset list --address=localhost:17080
```

With `k3s` stopped, `curl` exits with 7 (connection refused) and `kubectl`
reports `connection refused` on `127.0.0.1:6443`. Start `k3s` (needs root):

```bash
sudo systemctl start k3s
```

The user that runs the commands must be in the group `containerd` (the scripts
use `sg containerd`), and `~/.kube/config` must point at the cluster. Then
deploy Intrinsic Core itself, using the Getting Started guide linked under
[Installation and setup](#installation-and-setup).

**AMD GPU workstation, one command.** The script
`intrinsic_runtime/amd/recover_and_install.sh` of the `AMD_acceleration` branch
of Intrinsic Core does the whole bring-up in four steps: Intrinsic Core, the
OMTS solution in simulation built for the AMD GPU (§4.2), the three model
`DataAssets` (§4.1 and §4.3), and the pose estimator instance with the
workpiece estimator registration (§4.4). It is also the way back after the kubelet
evicted the pods. Run it as the user that owns the checkouts, with `k3s`
active:

```bash
~/GitHub/intrinsic-core/intrinsic_runtime/amd/recover_and_install.sh
```

Its requirements, all checked by the script or by its first lines:

- `k3s` is active and has no disk pressure (the script waits for that).
- At least 45 GB free on the disk that holds Bazel's output directory
  (`readlink -f bazel-bin`); the script stops otherwise.
- Passwordless `sudo` (the script runs `sudo systemd-run ... containerd_lease_gc.sh`
  after each step), or set `ROOT_RUN` to another command prefix that runs a
  script as root. The one-time script `k3s_disk_thresholds.sh` in the same
  directory must have been run as root once.
- The checkouts `~/GitHub/intrinsic-core` (branch `AMD_acceleration`, Git LFS
  pulled) and `~/GitHub/intrinsic-omts`, an unpacked `intrinsic-base` release
  binary (`CORE_DEPLOYER`), and the exported SAM 3 ONNX files
  (`SAM3_MODELS_DIR`, see §4.1 step 1). The defaults of these paths are listed
  in the header of the script.

On success the script ends with the line `DONE`; the pose estimator then
compiles its models, which you can follow with
`kubectl logs -n app-resources rs-nvidia-pose-estimator-service-0`. The step
logs are in `${LOG_DIR}` (default `/mnt/models/opt`), the overall log is
`recover.log` there. Once it is done, go to §4.5 or §4.6. On an NVIDIA GPU, or
for a manual bring-up, follow §4.1 to §4.4 in order.

#### 4.1. Build NVIDIA Pose Estimator model `DataAssets` (one-time build)

The three perception model `DataAssets` (`foundationpose_models`,
`foundationstereo_models`, and `sam3_models`) are tagged `manual` in
`@intrinsic-core` and are not built by `//:omts_solution`. Build the bundles
once on the host before installing them onto the deployed cluster (see the
[`nvidia_pose_estimator` README in `intrinsic-core`](https://github.com/intrinsic-ai/intrinsic-core/blob/main/intrinsic_perception/intrinsic/perception/service/nvidia_pose_estimator/README.md)
for architecture, TensorRT engine caching (NVIDIA build), and licensing
details). The assets hold the models' ONNX weights and are the same for both
GPU vendors; the service keeps its name on an AMD GPU:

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
simulated 3D camera renders). This step builds the GPU services, so on an AMD
GPU it must carry the three flags of
[GPU vendor](#gpu-vendor-nvidia-or-amd):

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

Right after a deployment the cluster may still replace the pod once more, so the
pod can disappear for a few seconds (`NotFound`). Wait until the new pod answers,
before going to §4.4:

```bash
until kubectl logs -n app-resources rs-nvidia-pose-estimator-service-0 2>/dev/null \
    | grep -q "Server listening"; do sleep 10; done; echo "pose estimator is listening"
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

# Optionally, plan the infeed grasp with MoveIt instead of the built-in cuboid-center
# heuristic (see §8):
bazel run //src:omts_app -- \
  --address=localhost:17080 \
  --config="configs/omts/app_config.yaml" \
  --grasp_planner=moveit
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
instead to make the choice permanent for a cell. The `grasp.moveit_*` config
fields (planning group, candidate surfaces, retract distance, timeout) only
apply to the `moveit` backend.

#### 4.6. Record a cycle to a video (simulation)

With the solution deployed in simulation, record one cycle to an MP4 on a
machine without a display (RViz, the ROS visualizer, renders on a virtual
display and ffmpeg grabs it):

```bash
# One cycle with the pick from the grid, without the camera (the default):
tools/viz/record_cycle.sh /tmp/omts_cycle.mp4

# One vision-guided cycle (output file, number of cycles, configuration):
tools/viz/record_cycle.sh /tmp/omts_vision_cycle.mp4 1 configs/omts/app_config.yaml
```

By default it runs [`configs/omts/app_config_grid.yaml`](configs/omts/app_config_grid.yaml)
(pick without the camera); the second command passes
`configs/omts/app_config.yaml` as the third argument, after the number of
cycles, for the vision-guided cycle. The script
builds with `--override_module=intrinsic-core=${CORE_OVERRIDE}` and
`--override_module=intrinsic_apis=${CORE_OVERRIDE}/intrinsic_apis` (default
`~/GitHub/intrinsic-core`); set `CORE_OVERRIDE=` to use the pinned Intrinsic
Core. Setup and the time-lapse option are in
[`tools/viz/README.md`](tools/viz/README.md).

Before the first recording, check these (the script does not):

```bash
systemctl is-active k3s && kubectl get pods -n app-resources   # §4.0: cluster up, solution deployed with --operation_mode=sim
ls /opt/ros/jazzy/setup.bash                       # ROS 2 Jazzy with ros-jazzy-rviz2 and ros-jazzy-rmw-zenoh-cpp
which Xvfb ffmpeg kubectl                          # xvfb and ffmpeg packages
ls "${RRI_PREFIX:-/mnt/models/opt/viz/ws/install}/lib" # resource_retriever_interfaces built for Jazzy
```

- The cluster must run the solution in simulation (§4.2, or §4.0 on an AMD
  GPU) and, for the vision-guided cycle, the pose estimator must be registered
  (§4.4) and its pod running (`kubectl get pod -n app-resources rs-nvidia-pose-estimator-service-0`).
- `RRI_PREFIX` is the install prefix of the package
  `resource_retriever_interfaces` built for ROS 2 Jazzy (a plain CMake build of
  that package, see [`tools/viz/README.md`](tools/viz/README.md)); the default
  `/mnt/models/opt/viz/ws/install` fits the development machine.
- `RUNS_DIR` (default `/mnt/models/opt/runs`) receives the log of each cycle
  (`app.log`, `summary.md`); `OMTS_VIZ_WORK` (default `/tmp/omts_viz`) holds the
  recorder's temporary files. `CORE_OVERRIDE` is described above.
- The script restarts the pod `rs-flowstate-ros-bridge-0`, starts a virtual
  display `:99`, waits 60 s for RViz to load the meshes, and connects to the
  Zenoh router at `tcp/127.0.0.1:17447`. It runs `omts_app` against whatever
  the cluster has deployed, so deploy with `--operation_mode=sim` (a solution
  deployed in `real` mode would move the physical robot).
- Duration, measured on 16 December 2026 on the development machine
  (wall-clock, including the start of the application): 146.2 s for the grid
  cycle and 169.3 s for the vision-guided cycle, plus the 60 s RViz start. The
  script prints `- result: success` and the wall time when the cycle ended
  well, and then the listing of the MP4 file.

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

MoveIt grasp planning is an opt-in alternative to the built-in cuboid-center
heuristic, supporting both the default `omts` cell (`robot_config: "omts"`) and
the `lab_bb_01` cell (`robot_config: "lab_bb_01"`, available in
`intrinsic-moveit` `v0.1.0+`). `//:omts_solution` automatically deploys and
configures both `ai.intrinsic.moveit_planning_service` and
`ai.intrinsic.moveit_plan_grasp_skill` for the selected `--//:setup`. The
integration code is third-party and lives under
[`third_party/intrinsic_moveit/`](third_party/intrinsic_moveit/README.md); it is
reachable two ways:

- **From the main application**: `bazel run //src:omts_app -- --grasp_planner=moveit`
  (or `grasp: {planner: "moveit"}` in `app_config.yaml`). Perception still
  localizes the workpiece, but MoveIt plans the grasp on it.
- **Standalone**: the `moveit_plan_grasp_and_move` CLI tool, for bringing the
  integration up and debugging candidates outside a production cycle.

See [`third_party/intrinsic_moveit/README.md`](third_party/intrinsic_moveit/README.md)
for architecture details, optional RViz visualization, and the tool reference.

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
