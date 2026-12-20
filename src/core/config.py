# Copyright 2026 Intrinsic Innovation LLC
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Cell configuration dataclasses and strict YAML loader for OMTS workcells."""

import dataclasses
import math
import pathlib
from typing import Any, TypeVar

import yaml

from src.core.types import GraspPlannerType, Touchdown
from src.grasping.params import SEARCH_FIELDS, check_search_value

_T = TypeVar("_T")


@dataclasses.dataclass(frozen=True)
class RobotConfig:
  """Configuration for the robot arm and moving tool frame.

  Attributes:
      arm_part_name: Name of the robot arm part in `solution.world`.
      tool_object_name: Name of the end-effector object in `solution.world`.
      tool_frame_name: Name of the TCP frame on `tool_object_name`.
      enclosure_object_name: Name of the cell enclosure object, if applicable.
  """

  arm_part_name: str
  tool_object_name: str
  tool_frame_name: str
  enclosure_object_name: str | None = None


@dataclasses.dataclass(frozen=True)
class GripperConfig:
  """Configuration for the end-effector gripper adapter.

  Attributes:
      type: Gripper adapter type (`'robotiq'` or `'dio'`).
      joint_name: Finger joint name for `RobotiqGripper`.
      open_position: Open stroke position in meters for `RobotiqGripper`.
      close_position: Closed stroke position in meters for `RobotiqGripper`.
      action_name: Optional action resource name for `RobotiqGripper`.
      dio_open_pin: Digital output index to open `DioGripper`.
      dio_close_pin: Digital output index to close `DioGripper`.
      dio_device_name: Optional ADIO device resource name for `DioGripper`.
      dio_output_block_name: Digital output block name for `DioGripper`.
  """

  type: str
  joint_name: str | None = None
  open_position: float | None = None
  close_position: float | None = None
  action_name: str | None = None
  dio_open_pin: int | None = None
  dio_close_pin: int | None = None
  dio_device_name: str | None = None
  dio_output_block_name: str | None = None

  def __post_init__(self) -> None:
    if self.type == "robotiq":
      required = ("joint_name", "open_position", "close_position")
    elif self.type == "dio":
      required = ("dio_open_pin", "dio_close_pin", "dio_output_block_name")
    else:
      return
    missing = [name for name in required if getattr(self, name) is None]
    if missing:
      raise KeyError(
        f"Missing required configuration field(s) {sorted(missing)} for "
        f"gripper type '{self.type}'"
      )


@dataclasses.dataclass(frozen=True)
class MachineConfig:
  """Configuration for CNC enclosure door, vise, and cycle handshake DIO.

  Attributes:
      door_open_pin: Digital output index to open the CNC door.
      door_close_pin: Digital output index to close the CNC door.
      vise_open_pin: Digital output index to open the pneumatic vise.
      vise_close_pin: Digital output index to clamp the pneumatic vise.
      cycle_start_pin: Digital output index pulsed to trigger cycle start.
      cycle_complete_input_pin: Optional digital input index for cycle done.
      device_name: ADIO device resource name (e.g. `'ur_module'`).
      enclosure_object_name: Scene object name for the CNC enclosure door.
      vise_object_name: Scene object name for the pneumatic vise.
      door_open_joints: Joint position vector for open enclosure door.
      door_closed_joints: Joint position vector for closed enclosure door.
      vise_open_joints: Joint position vector for open vise jaws.
      vise_closed_joints: Joint position vector for clamped vise jaws.
      output_block_name: Digital output block name on the ADIO device.
      input_block_name: Digital input block name on the ADIO device.
  """

  door_open_pin: int
  door_close_pin: int
  vise_open_pin: int
  vise_close_pin: int
  cycle_start_pin: int
  cycle_complete_input_pin: int | None
  device_name: str
  enclosure_object_name: str | None
  vise_object_name: str | None
  door_open_joints: tuple[float, ...]
  door_closed_joints: tuple[float, ...]
  vise_open_joints: tuple[float, ...]
  vise_closed_joints: tuple[float, ...]
  output_block_name: str
  input_block_name: str


@dataclasses.dataclass(frozen=True)
class VisionConfig:
  """Configuration for 3D perception and pose estimation.

  Attributes:
      camera_name: Resource name of the RGB-D camera.
      perception_service_name: Resource name of the pose estimation service.
      pose_estimator_id: Asset ID of the registered pose estimator.
      scene_object_id: Scene object ID updated upon pose detection.
      sensor_ids: Camera sensor stream IDs (e.g. `(1, 4)` for RGB-D).
      min_num_instances: Minimum detected part instances required per capture.
      infeed_mode: Infeed localization strategy (`'perception'` or `'grid'`).
      min_safe_z: Minimum allowable Z coordinate in `root` frame (meters).
      pose_in_root_frame: Whether the pose estimator already returns poses in
        the `root` frame.
  """

  camera_name: str
  perception_service_name: str
  pose_estimator_id: str
  scene_object_id: str
  sensor_ids: tuple[int, ...]
  min_num_instances: int
  infeed_mode: str
  min_safe_z: float
  pose_in_root_frame: bool = False


@dataclasses.dataclass(frozen=True)
class FramesConfig:
  """World transform frame names used across machine tending motions.

  Attributes:
      parent_object: World object owning the scene frames (e.g. `'root'`).
      view_frame: Camera observation pose frame name.
      pregrasp_frame: Pre-grasp approach frame name above the workpiece.
      grasp_frame: Target grasp frame name on the workpiece.
      machine_approach_frame: Entry/standby frame outside the CNC enclosure.
      preplace_vise_frame: Pre-placement approach frame above the CNC vise.
      place_vise_frame: Seated part frame inside the CNC vise.
      transit_frame: Optional intermediate waypoint frame for blended transits.
  """

  parent_object: str
  view_frame: str
  pregrasp_frame: str
  grasp_frame: str
  machine_approach_frame: str
  preplace_vise_frame: str
  place_vise_frame: str
  transit_frame: str | None = None


@dataclasses.dataclass(frozen=True)
class CycleConfig:
  """Execution, force, and motion parameters for the machine tending cycle.

  Attributes:
      num_cycles: Number of cycles to run (`1` = single, `>1` = finite loop,
        `<=0` = continuous loop).
      workpiece_id: Name of the workpiece object in `solution.world`.
      approach_offset_z: Vertical offset in meters from `grasp` to `pre_grasp`.
      standoff_distance_meters: Linear approach standoff distance in meters
        prior to compliant `move_to_contact` touchdown.
      retract_distance_meters: Tool `-Z` linear retract distance in meters.
      pick_touchdown_force_newtons: Force threshold for infeed pick contact (N).
      load_seat_force_newtons: Force threshold for seating part in vise (N).
      unload_touchdown_force_newtons: Force threshold for unload contact (N).
      return_touchdown_force_newtons: Force threshold for table placement (N).
      touchdown_timeout_seconds: Timeout for `move_to_contact` actions (s).
      machining_timeout_seconds: Maximum duration to wait for CNC cycle (s).
      return_shift: Optional configuration for applying a randomized positional
        shift when returning the workpiece. If None, the object is placed at
        the exact view frame location.
  """

  num_cycles: int
  workpiece_id: str
  approach_offset_z: float
  standoff_distance_meters: float
  retract_distance_meters: float
  pick_touchdown_force_newtons: float
  load_seat_force_newtons: float
  unload_touchdown_force_newtons: float
  return_touchdown_force_newtons: float
  touchdown_timeout_seconds: float
  machining_timeout_seconds: float
  return_shift: "ReturnShiftConfig | None" = None


@dataclasses.dataclass(frozen=True)
class ReturnShiftConfig:
  """Parameters for randomizing the placement position of the returned workpiece."""

  center_x: float
  center_y: float
  bounds_x: float
  bounds_y: float
  bounds_rz_degrees: float = 0.0
  # Samples tried before the return fails. A sample is dropped when the
  # approach to it cannot be planned, for example because no IK solution lies
  # within the joint limits.
  max_tries: int = 10


# Catalogue of parallel-jaw grippers, relative to the working directory like
# the default `--config`.
GRIPPER_CATALOG = pathlib.Path("configs/common/grippers.yaml")


@dataclasses.dataclass(frozen=True)
class JawGeometry:
  """Parallel-jaw geometry of a gripper in the gripper catalogue.

  Attributes:
      min_width_m: Smallest gap between the finger pads.
      max_width_m: Gap between the finger pads when fully open.
      contact_depth_m: Distance along the tool z axis from the tool frame to
        the finger pads.
      pad_width_m: Horizontal pad span across the contact face, perpendicular
        to the closing direction. Zero disables pad-end checks.
      pad_overhang_m: Distance each pad end may overhang past the contact face
        while still counting as supported.
      finger_thickness_m: Finger body thickness behind the open pad face,
        checked for clearance along the jaw axis.
  """

  min_width_m: float
  max_width_m: float
  contact_depth_m: float
  pad_width_m: float = 0.0
  pad_overhang_m: float = 0.0
  finger_thickness_m: float = 0.0


def load_gripper_jaws(name: str) -> JawGeometry:
  """Returns the jaw geometry of gripper `name` from the gripper catalogue.

  Raises:
      KeyError: If the catalogue has no gripper `name`.
  """
  catalog = yaml.safe_load(GRIPPER_CATALOG.read_text(encoding="utf-8")) or {}
  if name not in catalog:
    raise KeyError(
      f"Unknown gripper '{name}'; {GRIPPER_CATALOG} defines {sorted(catalog)}."
    )
  return JawGeometry(**catalog[name])


@dataclasses.dataclass(frozen=True)
class AntipodalMeshConfig:
  """Tunes the antipodal mesh grasp planner.

  Attributes:
      gripper: Gripper in `configs/common/grippers.yaml` that the planner
        requires.
      jaws: Its jaw geometry, set by `load_app_config`.
      pregrasp_distance_m: Distance in meters between the planned grasp and
        pre-grasp frames.
      max_approach_tilt_deg: Largest angle, in degrees, between a contact
        face's normal and the horizontal plane. It also absorbs tilt in the
        estimated workpiece pose.
      contact_edge_margin_m: Smallest height in meters between a contact and
        the workpiece's top or bottom.
      collision_margin_m: Clearance in meters required by the skill's
        collision checks.
      num_samples: Grasp search parameter. It and the fields below are
        described in `src.grasping.params.SearchParams`; None uses the
        planner default.
  """

  gripper: str | None = None
  jaws: JawGeometry | None = None
  pregrasp_distance_m: float = 0.1
  max_approach_tilt_deg: float = 10.0
  contact_edge_margin_m: float = 0.005
  collision_margin_m: float = 0.002
  num_samples: int | None = None
  max_candidates: int | None = None
  seed: int | None = None
  max_triangles: int | None = None
  friction_cone_half_angle_deg: float | None = None
  pad_contact_tolerance_m: float | None = None
  pad_edge_approach_clearance_m: float | None = None
  dedup_position_m: float | None = None
  dedup_yaw_deg: float | None = None

  def __post_init__(self) -> None:
    if self.pregrasp_distance_m <= 0.0:
      raise ValueError(
        "grasp.antipodal_mesh.pregrasp_distance_m must be positive, got "
        f"{self.pregrasp_distance_m}."
      )
    if not 0.0 <= self.max_approach_tilt_deg < 90.0:
      raise ValueError(
        "grasp.antipodal_mesh.max_approach_tilt_deg must be in [0, 90), got "
        f"{self.max_approach_tilt_deg}."
      )
    if self.contact_edge_margin_m < 0.0:
      raise ValueError(
        "grasp.antipodal_mesh.contact_edge_margin_m must not be negative, got "
        f"{self.contact_edge_margin_m}."
      )
    collision_margin_m = self.collision_margin_m
    if not math.isfinite(collision_margin_m) or collision_margin_m < 0.0:
      raise ValueError(
        "grasp.antipodal_mesh.collision_margin_m must be finite and "
        f"nonnegative, got {collision_margin_m}."
      )
    for name in SEARCH_FIELDS:
      value = getattr(self, name)
      if value is not None:
        check_search_value(name, value, prefix="grasp.antipodal_mesh.")


@dataclasses.dataclass(frozen=True)
class GraspConfig:
  """Selects and tunes the grasp planning backend used during the infeed pick.

  Only `planner` is meaningful for the built-in `'cuboid_center'` backend; the
  `moveit_*` fields are forwarded to the `intrinsic-moveit` integration and are
  ignored otherwise.

  Attributes:
      planner: Grasp planner backend (`'cuboid_center'`, `'moveit'`, or
        `'antipodal_mesh'`).
      antipodal_mesh: Settings for the antipodal mesh backend.
      moveit_tool_frame_name: MoveIt robot model link used as the grasp TCP.
        This is an SRDF link name, not an Object World frame.
      moveit_group_name: MoveIt planning group for the arm.
      moveit_end_effector_group: MoveIt end-effector group.
      moveit_surfaces: Workpiece surfaces to sample grasp candidates on
        (`0:+X, 1:-X, 2:+Y, 3:-Y, 4:+Z, 5:-Z`). Empty means every surface.
      moveit_num_rotations: Grasp candidates per surface, spread evenly about
        the surface normal.
      moveit_retract_dist_m: Distance in meters between the planned grasp and
        pre-grasp frames.
      moveit_timeout_ms: Grasp planning timeout in milliseconds.
      moveit_settle_seconds: Dwell before planning, letting the MoveIt planning
        scene catch up with the workpiece pose perception just published.
  """

  planner: str = GraspPlannerType.CUBOID_CENTER.value
  moveit_tool_frame_name: str = "hande_tcp"
  moveit_group_name: str = "ur_manipulator"
  moveit_end_effector_group: str = "hand"
  moveit_surfaces: tuple[int, ...] = ()
  moveit_num_rotations: int = 4
  moveit_retract_dist_m: float = 0.05
  moveit_timeout_ms: float = 15000.0
  moveit_settle_seconds: float = 0.3
  antipodal_mesh: AntipodalMeshConfig = dataclasses.field(
    default_factory=AntipodalMeshConfig
  )

  def __post_init__(self) -> None:
    valid = sorted(member.value for member in GraspPlannerType)
    if self.planner not in valid:
      raise ValueError(
        f"Unsupported grasp planner '{self.planner}' in section 'grasp'. "
        f"Expected one of {valid}."
      )
    if any(not 0 <= surface <= 5 for surface in self.moveit_surfaces):
      raise ValueError(
        f"moveit_surfaces entries must be in 0..5, got "
        f"{list(self.moveit_surfaces)}."
      )
    if self.moveit_num_rotations <= 0:
      raise ValueError(
        f"moveit_num_rotations must be positive, got "
        f"{self.moveit_num_rotations}."
      )
    if self.moveit_retract_dist_m <= 0.0:
      raise ValueError(
        f"moveit_retract_dist_m must be positive, got "
        f"{self.moveit_retract_dist_m}."
      )
    if self.moveit_timeout_ms <= 0.0:
      raise ValueError(
        f"moveit_timeout_ms must be positive, got {self.moveit_timeout_ms}."
      )
    if self.moveit_settle_seconds < 0.0:
      raise ValueError(
        f"moveit_settle_seconds must not be negative, got "
        f"{self.moveit_settle_seconds}."
      )

  @property
  def planner_type(self) -> GraspPlannerType:
    """Returns `planner` as its enum member."""
    return GraspPlannerType(self.planner)


@dataclasses.dataclass(frozen=True)
class AppConfig:
  """Top-level configuration for a machine tending cell deployment.

  Attributes:
      cell_name: Identifier of the configured workcell (e.g. `'omts'`).
      robot: Robot arm and tool frame configuration.
      gripper: End-effector gripper configuration.
      vision: 3D perception and pose estimation configuration.
      frames: Named world transform frames for motion planning.
      cycle: Cycle execution, force, and timeout parameters.
      machine: Optional CNC enclosure, vise, and handshake configuration.
      grasp: Grasp planner selection. Defaults to the built-in cuboid-center
        planner when the section is omitted.
  """

  cell_name: str
  robot: RobotConfig
  gripper: GripperConfig
  vision: VisionConfig
  frames: FramesConfig
  cycle: CycleConfig
  machine: MachineConfig | None = None
  grasp: GraspConfig = dataclasses.field(default_factory=GraspConfig)

  @property
  def pick_touchdown(self) -> Touchdown:
    """Returns compliant touchdown parameters for picking from the infeed."""
    return Touchdown(
      force_n=self.cycle.pick_touchdown_force_newtons,
      standoff_m=self.cycle.standoff_distance_meters,
      timeout_s=self.cycle.touchdown_timeout_seconds,
      retract_after_m=self.cycle.retract_distance_meters,
    )

  @property
  def load_touchdown(self) -> Touchdown:
    """Returns compliant touchdown parameters for seating into the CNC vise."""
    return Touchdown(
      force_n=self.cycle.load_seat_force_newtons,
      standoff_m=(
        self.cycle.standoff_distance_meters + self.cycle.retract_distance_meters
      ),
      timeout_s=self.cycle.touchdown_timeout_seconds,
      retract_after_m=0.0,
    )

  @property
  def unload_touchdown(self) -> Touchdown:
    """Returns compliant touchdown parameters for grasping from the CNC vise."""
    return Touchdown(
      force_n=self.cycle.unload_touchdown_force_newtons,
      standoff_m=(
        self.cycle.standoff_distance_meters + self.cycle.retract_distance_meters
      ),
      timeout_s=self.cycle.touchdown_timeout_seconds,
      retract_after_m=self.cycle.retract_distance_meters,
    )

  @property
  def return_touchdown(self) -> Touchdown:
    """Returns compliant touchdown parameters for returning to the infeed."""
    return Touchdown(
      force_n=self.cycle.return_touchdown_force_newtons,
      standoff_m=(
        self.cycle.standoff_distance_meters + self.cycle.retract_distance_meters
      ),
      timeout_s=self.cycle.touchdown_timeout_seconds,
      retract_after_m=0.0,
    )


def _construct_section(
  cls: type[_T],
  raw_data: dict[str, Any],
  section_name: str,
  file_path: pathlib.Path,
) -> _T:
  """Validates that all fields of `cls` exist in `raw_data[section_name]` and constructs it."""
  if section_name not in raw_data or not isinstance(
    raw_data[section_name], dict
  ):
    raise KeyError(
      f"Missing required configuration section '{section_name}' in {file_path}"
    )

  section_dict = dict(raw_data[section_name])
  if section_name == "gripper":
    gripper_type = section_dict.get("type")
    if gripper_type == "robotiq":
      required_fields = {
        "type",
        "joint_name",
        "open_position",
        "close_position",
      }
    elif gripper_type == "dio":
      required_fields = {
        "type",
        "dio_open_pin",
        "dio_close_pin",
        "dio_output_block_name",
      }
    else:
      required_fields = {"type"}
  else:
    required_fields = {
      f.name
      for f in dataclasses.fields(cls)  # type: ignore[arg-type]
      if f.default is dataclasses.MISSING
      and f.default_factory is dataclasses.MISSING
    }
  missing_fields = required_fields - set(section_dict.keys())
  if missing_fields:
    sorted_missing = sorted(missing_fields)
    raise KeyError(
      f"Missing required configuration field(s) {sorted_missing} in section "
      f"'{section_name}' of {file_path}"
    )

  if section_name == "vision" and isinstance(
    section_dict.get("sensor_ids"), list
  ):
    section_dict["sensor_ids"] = tuple(
      int(x) for x in section_dict["sensor_ids"]
    )
  elif section_name == "cycle" and section_dict.get("return_shift") is not None:
    section_dict["return_shift"] = ReturnShiftConfig(
      **section_dict["return_shift"]
    )
  elif section_name == "machine":
    for joint_key in (
      "door_open_joints",
      "door_closed_joints",
      "vise_open_joints",
      "vise_closed_joints",
    ):
      if isinstance(section_dict.get(joint_key), list):
        section_dict[joint_key] = tuple(
          float(x) for x in section_dict[joint_key]
        )
  elif section_name == "grasp":
    if "antipodal_mesh" in section_dict:
      section_dict["antipodal_mesh"] = AntipodalMeshConfig(
        **section_dict["antipodal_mesh"]
      )
    if isinstance(section_dict.get("moveit_surfaces"), list):
      section_dict["moveit_surfaces"] = tuple(
        int(x) for x in section_dict["moveit_surfaces"]
      )

  return cls(**section_dict)


def load_app_config(path: str | pathlib.Path) -> AppConfig:
  """Loads and strictly validates an AppConfig from a YAML or JSON configuration file.

  Fails loudly with KeyError if any required section or field is omitted.

  Args:
      path: File path to the YAML configuration file.

  Returns:
      Populated AppConfig dataclass instance.
  """
  file_path = pathlib.Path(path)
  content = file_path.read_text(encoding="utf-8")
  raw_data = yaml.safe_load(content)

  if not isinstance(raw_data, dict):
    raise ValueError(
      f"Configuration file {file_path} must contain a top-level mapping."
    )
  if "cell_name" not in raw_data or not raw_data["cell_name"]:
    raise KeyError(f"Missing required field 'cell_name' in {file_path}")

  machine_config = (
    _construct_section(MachineConfig, raw_data, "machine", file_path)
    if "machine" in raw_data and raw_data["machine"] is not None
    else None
  )
  grasp = raw_data.get("grasp") or {}
  # Old flat key -> its key under grasp.antipodal_mesh. Jaw geometry now comes
  # from the gripper catalogue, so the old jaws key points at `gripper`.
  for old_key, new_key in (
    ("antipodal_mesh_gripper", "gripper"),
    ("antipodal_mesh_jaws", "gripper"),
    ("antipodal_mesh_pregrasp_distance_m", "pregrasp_distance_m"),
    ("antipodal_mesh_max_approach_tilt_deg", "max_approach_tilt_deg"),
    ("antipodal_mesh_contact_edge_margin_m", "contact_edge_margin_m"),
    ("antipodal_mesh_collision_margin_m", "collision_margin_m"),
  ):
    if old_key in grasp:
      raise ValueError(
        f"grasp.{old_key} in {file_path} moved to "
        f"grasp.antipodal_mesh.{new_key}."
      )
  if "antipodal_mesh" in grasp:
    mesh = grasp["antipodal_mesh"]
    if not isinstance(mesh, dict):
      raise ValueError(
        f"grasp.antipodal_mesh in {file_path} must be a mapping."
      )
    if "jaws" in mesh:
      raise ValueError(
        f"Set grasp.antipodal_mesh.gripper in {file_path} instead of "
        f"grasp.antipodal_mesh.jaws, which comes from {GRIPPER_CATALOG}."
      )
  grasp_config = (
    _construct_section(GraspConfig, raw_data, "grasp", file_path)
    if "grasp" in raw_data and raw_data["grasp"] is not None
    else GraspConfig()
  )
  mesh_config = grasp_config.antipodal_mesh
  if mesh_config.gripper:
    grasp_config = dataclasses.replace(
      grasp_config,
      antipodal_mesh=dataclasses.replace(
        mesh_config, jaws=load_gripper_jaws(mesh_config.gripper)
      ),
    )

  return AppConfig(
    cell_name=str(raw_data["cell_name"]),
    robot=_construct_section(RobotConfig, raw_data, "robot", file_path),
    gripper=_construct_section(GripperConfig, raw_data, "gripper", file_path),
    machine=machine_config,
    vision=_construct_section(VisionConfig, raw_data, "vision", file_path),
    frames=_construct_section(FramesConfig, raw_data, "frames", file_path),
    cycle=_construct_section(CycleConfig, raw_data, "cycle", file_path),
    grasp=grasp_config,
  )


def with_workpiece(config: AppConfig, workpiece_id: str) -> AppConfig:
  """Returns `config` with another workpiece in the same cell.

  The workpiece's scene object and text-prompted pose estimator are named as
  for `raw_stock_2x3x5`: `ai.intrinsic.<workpiece_id>` and
  `ai.intrinsic.<workpiece_id>_estimator_text`.
  """
  return dataclasses.replace(
    config,
    vision=dataclasses.replace(
      config.vision,
      pose_estimator_id=f"ai.intrinsic.{workpiece_id}_estimator_text",
      scene_object_id=f"ai.intrinsic.{workpiece_id}",
    ),
    cycle=dataclasses.replace(config.cycle, workpiece_id=workpiece_id),
  )
