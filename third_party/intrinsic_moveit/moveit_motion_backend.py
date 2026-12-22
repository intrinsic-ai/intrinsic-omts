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

"""Two-stage MoveIt 2 motion backend implementing `MotionBackendInterface`.

Each arm move builds a Behavior Tree sequence of two skills:
1. `ai.intrinsic.moveit_plan_motion_skill` computes a collision-free geometric
   path through `moveit_planning_service` and writes it to the blackboard.
2. `ai.intrinsic.execute_geometric_trajectory` reads that path via
   `plan_action.result.path`, checks start-pose drift, applies B-spline
   smoothing and TOPP-RA time parameterization, validates collisions, and
   executes the trajectory through ICON.

When `retry_attempts > 1`, the sequence is wrapped in `bt.Retry` so a start-pose
drift error (`10101`) or transient planning failure replans from the live pose.
"""

from collections.abc import Sequence
from typing import Any

from intrinsic.math.proto import point_pb2, pose_pb2, quaternion_pb2
from intrinsic.solutions import behavior_tree as bt
from intrinsic.world.proto import (
  collision_settings_pb2,
  object_world_refs_pb2,
)

from src.core.config import RobotConfig
from src.core.types import JointPosition
from src.hardware.motion_backend import (
  MotionBackendInterface,
  PoseTuple,
  build_collision_settings,
  build_pose_proto,
  resolve_joint_target,
)
from src.utils.math_utils import (
  create_transform_node_ref,
  describe_motion_types,
  normalize_motion_types,
)
from src.utils.script_utils import create_dwell_task

DEFAULT_PLAN_SKILL_NAME = "moveit_plan_motion_skill"
DEFAULT_EXECUTE_SKILL_NAME = "execute_geometric_trajectory"
DEFAULT_TOOL_FRAME = "hande_tcp"


def _require_skill(solution: Any, skill_name: str) -> Any:
  """Returns `solution.skills.ai.intrinsic.<skill_name>` or raises."""
  try:
    skill = getattr(solution.skills.ai.intrinsic, skill_name)
  except AttributeError as exc:
    skill = None
    missing_exc: Exception | None = exc
  else:
    missing_exc = None

  if skill is None:
    if skill_name == DEFAULT_PLAN_SKILL_NAME:
      remediation = (
        "Install the MoveIt motion planning skill asset with "
        "'inctl asset install <moveit_plan_motion_skill.tar> --address "
        "<solution_address>'"
      )
    elif skill_name == DEFAULT_EXECUTE_SKILL_NAME:
      remediation = (
        "It ships with '//:omts_solution', so redeploy '//:omts_solution'"
      )
    else:
      remediation = "Install or redeploy the required skill asset"
    raise ValueError(
      f"Motion skill 'ai.intrinsic.{skill_name}' is not available in this "
      f"solution. {remediation} and then call 'solution.skills.update()' or "
      "reconnect."
    ) from missing_exc
  return skill


class MoveItTwoStageMotionBackend(MotionBackendInterface):
  """Two-stage MoveIt motion backend for single-robot OMTS cells."""

  def __init__(
    self,
    solution: Any,
    robot_config: RobotConfig,
    *,
    group_name: str = "ur_manipulator",
    tool_frame_name: str = DEFAULT_TOOL_FRAME,
    timeout_ms: float = 15000.0,
    retry_attempts: int = 2,
    blending_radius_rad: float = 0.05,
    enable_collision_validation: bool = True,
    settle_seconds: float = 0.0,
  ) -> None:
    """Initializes the MoveIt two-stage motion backend.

    Args:
        solution: Connected SBL deployment instance.
        robot_config: Robot arm part and Object World tool frame configuration.
        group_name: MoveIt SRDF planning group for the arm.
        tool_frame_name: MoveIt SRDF link name for the moving TCP.
        timeout_ms: Per-move planning timeout in milliseconds.
        retry_attempts: Maximum plan-and-execute attempts in `bt.Retry`.
        blending_radius_rad: B-spline corner blending radius in radians.
        enable_collision_validation: Whether `execute_geometric_trajectory`
          checks collisions on the smoothed trajectory.
        settle_seconds: Optional dwell before MoveIt planning.

    Raises:
        ValueError: If `group_name` or `tool_frame_name` is blank, `timeout_ms`
          is not positive, `retry_attempts` is less than 1,
          `blending_radius_rad` or `settle_seconds` is negative,
          `enable_collision_validation` is `False`, or either required skill is
          not installed in `solution`.
    """
    if not group_name.strip():
      raise ValueError("group_name must not be empty.")
    if not tool_frame_name.strip():
      raise ValueError("tool_frame_name must not be empty.")
    if timeout_ms <= 0.0:
      raise ValueError(f"timeout_ms must be positive, got {timeout_ms}.")
    if retry_attempts < 1:
      raise ValueError(
        f"retry_attempts must be at least 1, got {retry_attempts}."
      )
    if blending_radius_rad < 0.0:
      raise ValueError(
        f"blending_radius_rad must not be negative, got {blending_radius_rad}."
      )
    if not enable_collision_validation:
      raise ValueError(
        "enable_collision_validation must be True for MoveIt motion planning "
        "so ObjectWorld validates the full 64 mm FT spacer and gripper geometry."
      )
    if settle_seconds < 0.0:
      raise ValueError(
        f"settle_seconds must not be negative, got {settle_seconds}."
      )

    self._solution = solution
    self._arm_part_name = robot_config.arm_part_name
    self._tool_object_name = robot_config.tool_object_name
    self._world_tool_frame_name = robot_config.tool_frame_name
    self._group_name = group_name
    self._tool_frame_name = tool_frame_name
    self._timeout_ms = float(timeout_ms)
    self._retry_attempts = int(retry_attempts)
    self._blending_radius_rad = float(blending_radius_rad)
    self._enable_collision_validation = bool(enable_collision_validation)
    self._settle_seconds = float(settle_seconds)

    self._plan_skill = _require_skill(solution, DEFAULT_PLAN_SKILL_NAME)
    self._execute_skill = _require_skill(solution, DEFAULT_EXECUTE_SKILL_NAME)

  @property
  def arm_part(self) -> Any:
    """Retrieves the robot arm part from the solution world."""
    return getattr(self._solution.world, self._arm_part_name)

  @property
  def tool_frame_reference(
    self,
  ) -> object_world_refs_pb2.TransformNodeReference:
    """Constructs the Object World moving tool frame reference."""
    return create_transform_node_ref(
      self._tool_object_name, self._world_tool_frame_name
    )

  def _motion_type_enum(self, motion_type: str) -> Any:
    """Maps a motion type string to `MoveItPlanMotionParams.MotionType`."""
    motion_proto = self._plan_skill.ai.intrinsic.skills.moveit.MoveItPlanMotionParams.MotionType
    return {
      "LINEAR": motion_proto.LINEAR,
      "JOINT": motion_proto.JOINT,
    }.get(motion_type.upper(), motion_proto.ANY)

  def _build_plan_and_execute_node(
    self,
    plan_target_kwargs: dict[str, Any],
    motion_type: str,
    collision_settings: collision_settings_pb2.CollisionSettings | None,
    task_name: str,
  ) -> bt.Node:
    """Builds a `[Plan, Execute]` sequence wrapped in `bt.Retry`."""
    plan_kwargs: dict[str, Any] = {
      "robot": self.arm_part,
      "motion_type": self._motion_type_enum(motion_type),
      "group_name": self._group_name,
      "tool_frame": self._tool_frame_name,
      "timeout_ms": self._timeout_ms,
      **plan_target_kwargs,
    }
    if collision_settings is not None:
      plan_kwargs["collision_settings"] = collision_settings
    plan_action = self._plan_skill(**plan_kwargs)

    # `robot` (ResolvedDependency for ICON) is omitted so SBL's
    # recommended_config resolves the cell's ICON instance automatically.
    exec_kwargs: dict[str, Any] = {
      "path": plan_action.result.path,
      "arm_part": self.arm_part,
      "blending_radius_rad": self._blending_radius_rad,
      "enable_collision_validation": self._enable_collision_validation,
    }
    if collision_settings is not None:
      exec_kwargs["collision_settings"] = collision_settings
    exec_action = self._execute_skill(**exec_kwargs)

    children: list[bt.Node] = []
    if self._settle_seconds > 0.0:
      children.append(
        create_dwell_task(
          dwell_time_sec=self._settle_seconds,
          solution=self._solution,
          task_name=(f"Settle MoveIt Planning Scene ({self._settle_seconds}s)"),
        )
      )
    children.extend(
      [
        bt.Task(action=plan_action, name=f"Plan: {task_name}"),
        bt.Task(action=exec_action, name=f"Execute: {task_name}"),
      ]
    )

    if self._retry_attempts > 1:
      inner_seq = bt.Sequence(
        name=f"{task_name} (Plan & Execute)",
        children=children,
      )
      return bt.Retry(
        max_tries=self._retry_attempts,
        child=inner_seq,
        name=task_name,
      )
    return bt.Sequence(name=task_name, children=children)

  def _build_cartesian_segment_node(
    self,
    target_frame_name: str | None,
    target_object_name: str,
    motion_type: str,
    target_frame_offset: PoseTuple | None,
    collision_settings: collision_settings_pb2.CollisionSettings | None,
    task_name: str,
  ) -> bt.Node:
    """Builds a single two-stage Cartesian move using precomputed settings."""
    target_node_ref = create_transform_node_ref(
      target_object_name, target_frame_name
    )
    pose_kwargs: dict[str, Any] = {
      "moving_frame": self.tool_frame_reference,
      "target_frame": target_node_ref,
    }
    if target_frame_offset is not None:
      pose_kwargs["target_frame_offset"] = build_pose_proto(target_frame_offset)

    cartesian_target = (
      self._plan_skill.ai.intrinsic.skills.moveit.CartesianPoseTarget(
        **pose_kwargs
      )
    )
    return self._build_plan_and_execute_node(
      plan_target_kwargs={"cartesian_pose": cartesian_target},
      motion_type=motion_type,
      collision_settings=collision_settings,
      task_name=task_name,
    )

  def build_move_joint_task(
    self,
    joint_target: str | JointPosition | Sequence[float] | Any,
    name: str | None = None,
  ) -> bt.Node:
    """Builds a two-stage MoveIt joint motion node."""
    task_name, target_vec = resolve_joint_target(
      self.arm_part, joint_target, name
    )

    return self._build_plan_and_execute_node(
      plan_target_kwargs={"joint_position": target_vec},
      motion_type="JOINT",
      collision_settings=None,
      task_name=task_name,
    )

  def build_move_cartesian_task(
    self,
    target_frame_name: str | None,
    target_object_name: str,
    motion_type: str,
    *,
    allow_tool_z_rotation: bool = False,
    cone_opening_half_angle: float = 0.0,
    moving_frame_offset: tuple[float, float, float] | None = None,
    target_frame_offset: PoseTuple | None = None,
    excluded_collision_pairs: Sequence[tuple[str, str]] | None = None,
    name: str | None = None,
  ) -> bt.Node:
    """Builds a two-stage MoveIt Cartesian motion node.

    Raises:
        NotImplementedError: If `allow_tool_z_rotation` is `True` or
          `moving_frame_offset` is not `None`.
    """
    del cone_opening_half_angle
    if allow_tool_z_rotation:
      raise NotImplementedError(
        "MoveItTwoStageMotionBackend does not support "
        "allow_tool_z_rotation=True in v1; use --motion_planner=intrinsic."
      )
    if moving_frame_offset is not None:
      raise NotImplementedError(
        "MoveItTwoStageMotionBackend does not support moving_frame_offset "
        "in v1; use --motion_planner=intrinsic."
      )

    target_desc = (
      f"{target_object_name}/{target_frame_name}"
      if target_frame_name
      else target_object_name
    )
    task_name = name or f"Move to {target_desc} ({motion_type})"
    collision_settings = build_collision_settings(
      self._solution, excluded_collision_pairs
    )
    return self._build_cartesian_segment_node(
      target_frame_name=target_frame_name,
      target_object_name=target_object_name,
      motion_type=motion_type,
      target_frame_offset=target_frame_offset,
      collision_settings=collision_settings,
      task_name=task_name,
    )

  def build_move_blended_cartesian_task(
    self,
    target_frames: Sequence[tuple[str, str]],
    motion_type: str | Sequence[str] = "ANY",
    target_frame_offset: PoseTuple | None = None,
    excluded_collision_pairs: Sequence[tuple[str, str]] | None = None,
    name: str | None = None,
  ) -> bt.Node:
    """Splits a multi-frame transit into sequential MoveIt Cartesian moves.

    Applies `target_frame_offset` on the final segment only and forwards
    `excluded_collision_pairs` to every segment.
    """
    if not target_frames:
      raise ValueError("target_frames must contain at least one target frame.")

    motion_types = normalize_motion_types(motion_type, len(target_frames))
    path_desc = " -> ".join(f"{obj}/{frame}" for obj, frame in target_frames)
    modes_desc = describe_motion_types(motion_types)
    task_name = name or f"Blended Move through {path_desc} ({modes_desc})"
    collision_settings = build_collision_settings(
      self._solution, excluded_collision_pairs
    )

    if len(target_frames) == 1:
      obj_name, frame_name = target_frames[0]
      return self._build_cartesian_segment_node(
        target_frame_name=frame_name,
        target_object_name=obj_name,
        motion_type=motion_types[0],
        target_frame_offset=target_frame_offset,
        collision_settings=collision_settings,
        task_name=task_name,
      )

    last_idx = len(target_frames) - 1
    segment_nodes: list[bt.Node] = []
    for idx, ((obj_name, frame_name), segment_type) in enumerate(
      zip(target_frames, motion_types, strict=True)
    ):
      seg_offset = target_frame_offset if idx == last_idx else None
      seg_name = (
        f"{task_name} [{idx + 1}/{len(target_frames)}: "
        f"{obj_name}/{frame_name} ({segment_type})]"
      )
      segment_nodes.append(
        self._build_cartesian_segment_node(
          target_frame_name=frame_name,
          target_object_name=obj_name,
          motion_type=segment_type,
          target_frame_offset=seg_offset,
          collision_settings=collision_settings,
          task_name=seg_name,
        )
      )

    return bt.Sequence(name=task_name, children=segment_nodes)

  def build_move_relative_cartesian_task(
    self,
    translation: tuple[float, float, float],
    motion_type: str = "LINEAR",
    excluded_collision_pairs: Sequence[tuple[str, str]] | None = None,
    name: str | None = None,
  ) -> bt.Node:
    """Builds a two-stage relative Cartesian move in the live tool frame."""
    task_name = (
      name
      or f"Move relative ({translation[0]:.3f}, {translation[1]:.3f},"
      f" {translation[2]:.3f}) [{motion_type}]"
    )
    # Omit `reference_frame` so moveit_planning_service applies `relative_pose`
    # in the live moving tool frame (e.g., -Z retract after move_to_contact).
    relative_target = (
      self._plan_skill.ai.intrinsic.skills.moveit.RelativeCartesianPoseTarget(
        moving_frame=self.tool_frame_reference,
        relative_pose=pose_pb2.Pose(
          position=point_pb2.Point(
            x=float(translation[0]),
            y=float(translation[1]),
            z=float(translation[2]),
          ),
          orientation=quaternion_pb2.Quaternion(x=0.0, y=0.0, z=0.0, w=1.0),
        ),
      )
    )
    collision_settings = build_collision_settings(
      self._solution, excluded_collision_pairs
    )
    return self._build_plan_and_execute_node(
      plan_target_kwargs={"relative_cartesian_pose": relative_target},
      motion_type=motion_type,
      collision_settings=collision_settings,
      task_name=task_name,
    )
