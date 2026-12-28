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

"""Robot adapter building vendor-neutral SBL motion and attachment tasks."""

from collections.abc import Sequence
from typing import Any

from intrinsic.manipulation.skills.force import move_to_contact_pb2
from intrinsic.math.proto import vector3_pb2
from intrinsic.solutions import behavior_tree as bt
from intrinsic.world.proto import object_world_refs_pb2

from src.core.config import RobotConfig
from src.core.types import JointPosition
from src.hardware.motion_backend import (
  DefaultMotionBackend,
  MotionBackendInterface,
  PoseTuple,
)
from src.utils.math_utils import create_transform_node_ref


class Robot:
  """Robot arm adapter targeting Intrinsic SBL skills.

  Delegates collision-free motion task construction to a
  `MotionBackendInterface` strategy (defaulting to `DefaultMotionBackend`
  using `move_robot`), while directly owning `move_to_contact`,
  `attach_object_to_robot`, and `detach_object`.
  """

  def __init__(
    self,
    solution: Any,
    config: RobotConfig,
    motion_backend: MotionBackendInterface | None = None,
  ) -> None:
    """Initializes the robot adapter with collision checking enabled.

    Args:
        solution: Connected SBL deployment instance (from deployments.connect).
        config: Scoped RobotConfig defining arm part and tool frame names.
        motion_backend: Optional motion planning backend strategy. Defaults to
          `DefaultMotionBackend` (`ai.intrinsic.move_robot`).
    """
    self._solution = solution
    self._arm_part_name = config.arm_part_name
    self._tool_object_name = config.tool_object_name
    self._tool_frame_name = config.tool_frame_name
    self._move_to_contact_skill = solution.skills.ai.intrinsic.move_to_contact
    self._motion_backend: MotionBackendInterface = (
      motion_backend
      if motion_backend is not None
      else DefaultMotionBackend(solution=solution, config=config)
    )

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

  def build_move_joint_task(
    self,
    joint_target: str | JointPosition | Sequence[float] | Any,
    name: str | None = None,
  ) -> bt.Node:
    """Builds a joint motion task via the configured motion backend."""
    return self._motion_backend.build_move_joint_task(
      joint_target=joint_target,
      name=name,
    )

  def build_move_to_joint_position_task(
    self,
    joint_position: JointPosition,
    name: str | None = None,
  ) -> bt.Node:
    """Builds a task to move the robot arm to an explicit `JointPosition`."""
    return self.build_move_joint_task(
      joint_target=joint_position,
      name=name,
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
    """Builds a Cartesian motion task aligning tool to target frame."""
    return self._motion_backend.build_move_cartesian_task(
      target_frame_name=target_frame_name,
      target_object_name=target_object_name,
      motion_type=motion_type,
      allow_tool_z_rotation=allow_tool_z_rotation,
      cone_opening_half_angle=cone_opening_half_angle,
      moving_frame_offset=moving_frame_offset,
      target_frame_offset=target_frame_offset,
      excluded_collision_pairs=excluded_collision_pairs,
      name=name,
    )

  def build_move_blended_cartesian_task(
    self,
    target_frames: Sequence[tuple[str, str]],
    motion_type: str | Sequence[str] = "ANY",
    target_frame_offset: PoseTuple | None = None,
    excluded_collision_pairs: Sequence[tuple[str, str]] | None = None,
    name: str | None = None,
  ) -> bt.Node:
    """Builds a multi-frame Cartesian trajectory via the motion backend."""
    return self._motion_backend.build_move_blended_cartesian_task(
      target_frames=target_frames,
      motion_type=motion_type,
      target_frame_offset=target_frame_offset,
      excluded_collision_pairs=excluded_collision_pairs,
      name=name,
    )

  def build_move_relative_cartesian_task(
    self,
    translation: tuple[float, float, float],
    motion_type: str = "LINEAR",
    excluded_collision_pairs: Sequence[tuple[str, str]] | None = None,
    name: str | None = None,
  ) -> bt.Node:
    """Builds a relative Cartesian motion task along tool frames."""
    return self._motion_backend.build_move_relative_cartesian_task(
      translation=translation,
      motion_type=motion_type,
      excluded_collision_pairs=excluded_collision_pairs,
      name=name,
    )

  def build_move_to_contact_task(
    self,
    direction: tuple[float, float, float],
    contact_force_newtons: float,
    timeout_seconds: float,
    name: str | None = None,
  ) -> bt.Node:
    """Builds an SBL `move_to_contact` compliance task."""
    task_name = name or "Compliant Move to Contact"

    fixed_vector = move_to_contact_pb2.FixedVector(
      direction=vector3_pb2.Vector3(
        x=direction[0], y=direction[1], z=direction[2]
      )
    )

    not_compliant = move_to_contact_pb2.MoveToContactParams.NotCompliant()
    skill_action = self._move_to_contact_skill(
      tool=self.tool_frame_reference,
      fixed_vector=fixed_vector,
      contact_force=float(contact_force_newtons),
      timeout_sec=float(timeout_seconds),
      no_translational_compliance=not_compliant,
      no_rotational_compliance=not_compliant,
    )
    return bt.Task(action=skill_action, name=task_name)

  def build_attach_object_task(
    self,
    object_name: str,
    name: str | None = None,
  ) -> bt.Node:
    """Builds an SBL `attach_object_to_robot` task for the gripper."""
    task_name = name or f"Attach {object_name} to {self._tool_object_name}"
    attach_skill = self._solution.skills.ai.intrinsic.attach_object_to_robot
    gripper_ref = object_world_refs_pb2.ObjectReference(
      by_name=object_world_refs_pb2.ObjectReferenceByName(
        object_name=self._tool_object_name
      )
    )
    object_ref = object_world_refs_pb2.ObjectReference(
      by_name=object_world_refs_pb2.ObjectReferenceByName(
        object_name=object_name
      )
    )
    action = attach_skill(
      gripper_entity=gripper_ref,
      object_entity=object_ref,
    )
    return bt.Task(action=action, name=task_name)

  def build_detach_object_task(
    self,
    object_name: str,
    name: str | None = None,
  ) -> bt.Node:
    """Builds an SBL `detach_object` task for the gripper."""
    task_name = name or f"Detach {object_name} from {self._tool_object_name}"
    detach_skill = self._solution.skills.ai.intrinsic.detach_object
    gripper_ref = object_world_refs_pb2.ObjectReference(
      by_name=object_world_refs_pb2.ObjectReferenceByName(
        object_name=self._tool_object_name
      )
    )
    object_ref = object_world_refs_pb2.ObjectReference(
      by_name=object_world_refs_pb2.ObjectReferenceByName(
        object_name=object_name
      )
    )
    action = detach_skill(
      gripper_entity=gripper_ref,
      object_entity=object_ref,
    )
    return bt.Task(action=action, name=task_name)
