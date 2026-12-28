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

"""Motion planning backend interface and default Intrinsic implementation."""

import abc
from collections.abc import Sequence
from typing import Any

from intrinsic.icon.proto import joint_space_pb2
from intrinsic.math.proto import (
  point_pb2,
  pose_pb2,
  quaternion_pb2,
  vector3_pb2,
)
from intrinsic.motion_planning.proto.v1 import geometric_constraints_pb2
from intrinsic.solutions import behavior_tree as bt
from intrinsic.world.proto import (
  collision_action_pb2,
  collision_settings_pb2,
  object_world_refs_pb2,
)

from src.core.config import RobotConfig
from src.core.types import JointPosition
from src.utils.math_utils import (
  create_transform_node_ref,
  describe_motion_types,
  normalize_motion_types,
  object_exists_in_world,
)

PoseTuple = tuple[
  tuple[float, float, float],
  tuple[float, float, float, float],
]


def build_pose_proto(pose: PoseTuple) -> pose_pb2.Pose:
  """Converts a `((x, y, z), (qx, qy, qz, qw))` tuple to `pose_pb2.Pose`."""
  pos, quat = pose
  return pose_pb2.Pose(
    position=point_pb2.Point(
      x=float(pos[0]),
      y=float(pos[1]),
      z=float(pos[2]),
    ),
    orientation=quaternion_pb2.Quaternion(
      x=float(quat[0]),
      y=float(quat[1]),
      z=float(quat[2]),
      w=float(quat[3]),
    ),
  )


def to_joint_vec(target: Any) -> joint_space_pb2.JointVec | Any:
  """Normalizes joint targets into `intrinsic_proto.icon.JointVec`.

  SBL auto-converts `JointConfiguration` to `JointVec`, but rejects plain
  `list[float]` values with `TypeError`. Converting `JointPosition`,
  `JointConfiguration`, and float sequences into `JointVec` works consistently
  across `move_robot`, `moveit_plan_motion_skill`, and unit tests.
  """
  if isinstance(target, joint_space_pb2.JointVec):
    return target
  if isinstance(target, JointPosition):
    return joint_space_pb2.JointVec(joints=target.to_list())
  joint_position = getattr(target, "joint_position", None)
  if isinstance(joint_position, Sequence) and not isinstance(
    joint_position, (str, bytes)
  ):
    return joint_space_pb2.JointVec(joints=[float(v) for v in joint_position])
  if isinstance(target, Sequence) and not isinstance(target, (str, bytes)):
    return joint_space_pb2.JointVec(joints=[float(v) for v in target])
  return target


def resolve_joint_target(
  arm_part: Any,
  joint_target: str | JointPosition | Sequence[float] | Any,
  name: str | None = None,
) -> tuple[str, joint_space_pb2.JointVec | Any]:
  """Resolves a joint target into `(task_name, JointVec)`."""
  if isinstance(joint_target, str):
    task_name = name or f"Move to {joint_target}"
    raw_target = getattr(arm_part.joint_configurations, joint_target)
    return task_name, to_joint_vec(raw_target)
  if isinstance(joint_target, JointPosition):
    task_name = name or f"Move to JointPosition {joint_target.to_list()}"
    return task_name, to_joint_vec(joint_target)
  if isinstance(joint_target, Sequence) and not isinstance(joint_target, bytes):
    values = [float(v) for v in joint_target]
    task_name = name or f"Move to Joint {values}"
    return task_name, to_joint_vec(values)
  return name or "Move Joint", to_joint_vec(joint_target)


def _existing_world_objects(solution: Any) -> frozenset[str] | None:
  """Returns cached world object names when `list_object_names()` is available."""
  world = getattr(solution, "world", None)
  if world is None:
    return frozenset()
  list_object_names = getattr(world, "list_object_names", None)
  if callable(list_object_names):
    names = list_object_names()
    if isinstance(names, (list, tuple, set, frozenset)):
      return frozenset(names)
  return None


def build_collision_settings(
  solution: Any,
  excluded_collision_pairs: Sequence[tuple[str, str]] | None,
) -> collision_settings_pb2.CollisionSettings | None:
  """Builds scoped `CollisionSettings` for valid world object pairs."""
  if not excluded_collision_pairs:
    return None
  existing_objects = _existing_world_objects(solution)
  if existing_objects is not None:
    valid_pairs = [
      (left_obj, right_obj)
      for left_obj, right_obj in excluded_collision_pairs
      if left_obj in existing_objects and right_obj in existing_objects
    ]
  else:
    valid_pairs = [
      (left_obj, right_obj)
      for left_obj, right_obj in excluded_collision_pairs
      if object_exists_in_world(solution, left_obj)
      and object_exists_in_world(solution, right_obj)
    ]
  if not valid_pairs:
    return None
  collision_rules = [
    collision_settings_pb2.CollisionSettings.CollisionRule(
      left=[
        collision_settings_pb2.ObjectOrEntityReference(
          object=object_world_refs_pb2.ObjectReference(
            by_name=object_world_refs_pb2.ObjectReferenceByName(
              object_name=left_obj,
            )
          )
        )
      ],
      right=[
        collision_settings_pb2.ObjectOrEntityReference(
          object=object_world_refs_pb2.ObjectReference(
            by_name=object_world_refs_pb2.ObjectReferenceByName(
              object_name=right_obj,
            )
          )
        )
      ],
      collision_action=collision_action_pb2.CollisionAction(
        is_excluded=True,
      ),
    )
    for left_obj, right_obj in valid_pairs
  ]
  return collision_settings_pb2.CollisionSettings(
    disable_collision_checking=False,
    collision_rules=collision_rules,
  )


class MotionBackendInterface(abc.ABC):
  """Abstract strategy building Behavior Tree nodes for arm motion."""

  @abc.abstractmethod
  def build_move_joint_task(
    self,
    joint_target: str | JointPosition | Sequence[float] | Any,
    name: str | None = None,
  ) -> bt.Node:
    """Builds a task moving the robot arm to a joint target."""
    raise NotImplementedError

  @abc.abstractmethod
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
    """Builds a task moving the tool frame to a Cartesian target."""
    raise NotImplementedError

  @abc.abstractmethod
  def build_move_blended_cartesian_task(
    self,
    target_frames: Sequence[tuple[str, str]],
    motion_type: str | Sequence[str] = "ANY",
    target_frame_offset: PoseTuple | None = None,
    excluded_collision_pairs: Sequence[tuple[str, str]] | None = None,
    name: str | None = None,
  ) -> bt.Node:
    """Builds a task moving through multiple Cartesian target frames."""
    raise NotImplementedError

  @abc.abstractmethod
  def build_move_relative_cartesian_task(
    self,
    translation: tuple[float, float, float],
    motion_type: str = "LINEAR",
    excluded_collision_pairs: Sequence[tuple[str, str]] | None = None,
    name: str | None = None,
  ) -> bt.Node:
    """Builds a relative Cartesian motion task in the moving tool frame."""
    raise NotImplementedError


class DefaultMotionBackend(MotionBackendInterface):
  """Default motion backend targeting `ai.intrinsic.move_robot`."""

  def __init__(self, solution: Any, config: RobotConfig) -> None:
    """Initializes the default Intrinsic motion backend.

    Args:
        solution: Connected SBL deployment instance.
        config: Scoped RobotConfig defining arm part and tool frame names.
    """
    self._solution = solution
    self._arm_part_name = config.arm_part_name
    self._tool_object_name = config.tool_object_name
    self._tool_frame_name = config.tool_frame_name
    self._move_robot_skill = solution.skills.ai.intrinsic.move_robot

  @property
  def arm_part(self) -> Any:
    """Retrieves the robot arm part from the solution world."""
    return getattr(self._solution.world, self._arm_part_name)

  @property
  def tool_frame_reference(
    self,
  ) -> object_world_refs_pb2.TransformNodeReference:
    """Constructs the moving tool frame reference (gripper TCP)."""
    return create_transform_node_ref(
      self._tool_object_name, self._tool_frame_name
    )

  def _motion_type_enum(self, motion_type: str) -> Any:
    """Maps a motion type string to `MotionSegment.MotionType` enum."""
    motion_proto = (
      self._move_robot_skill.intrinsic_proto.skills.MotionSegment.MotionType
    )
    return {
      "LINEAR": motion_proto.LINEAR,
      "JOINT": motion_proto.JOINT,
    }.get(motion_type.upper(), motion_proto.ANY)

  def build_move_joint_task(
    self,
    joint_target: str | JointPosition | Sequence[float] | Any,
    name: str | None = None,
  ) -> bt.Node:
    """Builds an SBL `move_robot` joint motion task."""
    task_name, target_pos = resolve_joint_target(
      self.arm_part, joint_target, name
    )

    motion_segment = (
      self._move_robot_skill.intrinsic_proto.skills.MotionSegment(
        joint_position=target_pos,
        motion_type=self._motion_type_enum("JOINT"),
      )
    )
    skill_action = self._move_robot_skill(
      motion_segments=[motion_segment],
      arm_part=self.arm_part,
    )
    return bt.Task(action=skill_action, name=task_name)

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
    """Builds an SBL `move_robot` Cartesian motion task."""
    target_desc = (
      f"{target_object_name}/{target_frame_name}"
      if target_frame_name
      else target_object_name
    )
    task_name = name or f"Move to {target_desc} ({motion_type})"
    target_node_ref = create_transform_node_ref(
      target_object_name, target_frame_name
    )
    motion_type_enum = self._motion_type_enum(motion_type)

    if allow_tool_z_rotation:
      pos_equality = geometric_constraints_pb2.PositionEquality(
        moving_frame=self.tool_frame_reference,
        target_frame=target_node_ref,
      )
      if moving_frame_offset is not None:
        pos_equality.moving_frame_offset.CopyFrom(
          point_pb2.Point(
            x=moving_frame_offset[0],
            y=moving_frame_offset[1],
            z=moving_frame_offset[2],
          )
        )
      if target_frame_offset is not None:
        pos, _ = target_frame_offset
        pos_equality.target_frame_offset.CopyFrom(
          point_pb2.Point(x=pos[0], y=pos[1], z=pos[2])
        )

      rot_cone_target_frame = create_transform_node_ref("root")
      rot_cone = geometric_constraints_pb2.RotationCone(
        moving_frame=self.tool_frame_reference,
        target_frame=rot_cone_target_frame,
        moving_axis=vector3_pb2.Vector3(x=0.0, y=0.0, z=1.0),
        target_axis=vector3_pb2.Vector3(x=0.0, y=0.0, z=-1.0),
        cone_opening_half_angle=cone_opening_half_angle,
      )
      constraint_intersection = (
        geometric_constraints_pb2.ConstraintIntersection(
          constraints=[
            geometric_constraints_pb2.GeometricConstraint(
              position_equality=pos_equality
            ),
            geometric_constraints_pb2.GeometricConstraint(
              rotation_cone=rot_cone
            ),
          ]
        )
      )
      segment_kwargs: dict[str, Any] = {
        "constraint_intersection": constraint_intersection,
        "motion_type": motion_type_enum,
      }
    else:
      cartesian_pose = geometric_constraints_pb2.PoseEquality(
        moving_frame=self.tool_frame_reference,
        target_frame=target_node_ref,
      )
      if target_frame_offset is not None:
        cartesian_pose.target_frame_offset.CopyFrom(
          build_pose_proto(target_frame_offset)
        )
      segment_kwargs = {
        "cartesian_pose": cartesian_pose,
        "motion_type": motion_type_enum,
      }

    collision_settings = build_collision_settings(
      self._solution, excluded_collision_pairs
    )
    if collision_settings is not None:
      segment_kwargs["collision_settings"] = collision_settings

    motion_segment = (
      self._move_robot_skill.intrinsic_proto.skills.MotionSegment(
        **segment_kwargs
      )
    )
    skill_action = self._move_robot_skill(
      motion_segments=[motion_segment],
      arm_part=self.arm_part,
    )
    return bt.Task(action=skill_action, name=task_name)

  def build_move_blended_cartesian_task(
    self,
    target_frames: Sequence[tuple[str, str]],
    motion_type: str | Sequence[str] = "ANY",
    target_frame_offset: PoseTuple | None = None,
    excluded_collision_pairs: Sequence[tuple[str, str]] | None = None,
    name: str | None = None,
  ) -> bt.Node:
    """Builds an SBL `move_robot` task for a blended multi-frame trajectory."""
    if not target_frames:
      raise ValueError("target_frames must contain at least one target frame.")

    motion_types = normalize_motion_types(motion_type, len(target_frames))
    path_desc = " -> ".join(f"{obj}/{frame}" for obj, frame in target_frames)
    modes_desc = describe_motion_types(motion_types)
    task_name = name or f"Blended Move through {path_desc} ({modes_desc})"

    collision_settings = build_collision_settings(
      self._solution, excluded_collision_pairs
    )

    motion_segments = []
    last_idx = len(target_frames) - 1
    for idx, ((obj_name, frame_name), segment_type) in enumerate(
      zip(target_frames, motion_types, strict=True)
    ):
      target_node_ref = create_transform_node_ref(obj_name, frame_name)
      cartesian_pose = geometric_constraints_pb2.PoseEquality(
        moving_frame=self.tool_frame_reference,
        target_frame=target_node_ref,
      )
      if idx == last_idx and target_frame_offset is not None:
        cartesian_pose.target_frame_offset.CopyFrom(
          build_pose_proto(target_frame_offset)
        )
      segment_kwargs: dict[str, Any] = {
        "cartesian_pose": cartesian_pose,
        "motion_type": self._motion_type_enum(segment_type),
      }
      if collision_settings is not None:
        segment_kwargs["collision_settings"] = collision_settings
      motion_segments.append(
        self._move_robot_skill.intrinsic_proto.skills.MotionSegment(
          **segment_kwargs
        )
      )

    skill_action = self._move_robot_skill(
      motion_segments=motion_segments,
      arm_part=self.arm_part,
    )
    return bt.Task(action=skill_action, name=task_name)

  def build_move_relative_cartesian_task(
    self,
    translation: tuple[float, float, float],
    motion_type: str = "LINEAR",
    excluded_collision_pairs: Sequence[tuple[str, str]] | None = None,
    name: str | None = None,
  ) -> bt.Node:
    """Builds a relative Cartesian motion task along tool frames."""
    task_name = (
      name
      or f"Move relative ({translation[0]:.3f}, {translation[1]:.3f},"
      f" {translation[2]:.3f}) [{motion_type}]"
    )

    relative_cartesian_pose = geometric_constraints_pb2.RelativePoseEquality(
      moving_frame=self.tool_frame_reference,
      relative_pose=pose_pb2.Pose(
        position=point_pb2.Point(
          x=translation[0], y=translation[1], z=translation[2]
        ),
        orientation=quaternion_pb2.Quaternion(x=0.0, y=0.0, z=0.0, w=1.0),
      ),
    )
    segment_kwargs: dict[str, Any] = {
      "relative_cartesian_pose": relative_cartesian_pose,
      "motion_type": self._motion_type_enum(motion_type),
    }
    collision_settings = build_collision_settings(
      self._solution, excluded_collision_pairs
    )
    if collision_settings is not None:
      segment_kwargs["collision_settings"] = collision_settings

    motion_segment = (
      self._move_robot_skill.intrinsic_proto.skills.MotionSegment(
        **segment_kwargs
      )
    )
    skill_action = self._move_robot_skill(
      motion_segments=[motion_segment],
      arm_part=self.arm_part,
    )
    return bt.Task(action=skill_action, name=task_name)
