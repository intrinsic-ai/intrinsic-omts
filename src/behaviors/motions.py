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

"""Reusable motion tasks and building blocks for robot arm movements."""

from collections.abc import Sequence

from intrinsic.solutions import behavior_tree as bt

from src.core.config import AppConfig
from src.core.types import Touchdown
from src.hardware.robot import Robot


def create_move_to_frame_task(
  robot: Robot,
  frame_name: str | None,
  parent_object: str | None = None,
  motion_type: str = "ANY",
  allow_tool_z_rotation: bool = False,
  cone_opening_half_angle: float = 0.0,
  moving_frame_offset: tuple[float, float, float] | None = None,
  target_frame_offset: (
    tuple[tuple[float, float, float], tuple[float, float, float, float]] | None
  ) = None,
  excluded_collision_pairs: Sequence[tuple[str, str]] | None = None,
  task_name: str | None = None,
  *,
  config: AppConfig | None = None,
) -> bt.Node:
  """Builds a Cartesian motion task moving the arm tool to a target frame.

  Args:
      robot: Robot controller adapter.
      frame_name: Target frame name on `parent_object`, or None to target the
        object root directly.
      parent_object: World object owning the target frame (e.g. 'root').
      motion_type: Trajectory interpolation mode ('ANY', 'LINEAR', or 'JOINT').
      allow_tool_z_rotation: If True, relaxes orientation to a rotation cone
        around tool Z instead of strict PoseEquality.
      cone_opening_half_angle: Allowed tilt half-angle in radians when
        `allow_tool_z_rotation` is True.
      moving_frame_offset: Optional (x, y, z) translation offset on the tool.
      target_frame_offset: Optional ((x, y, z), (qx, qy, qz, qw)) pose offset
        relative to the target frame.
      excluded_collision_pairs: Optional pairs of object names to exclude from
        collision checking during this motion segment.
      task_name: Optional custom name for the Behavior Tree task node.
      config: Optional application configuration to resolve `parent_object`.

  Returns:
      Configured SBL Behavior Tree Task node.
  """
  parent = parent_object or (
    config.frames.parent_object if config is not None else "root"
  )
  target_desc = f"{parent}/{frame_name}" if frame_name else parent
  return robot.build_move_cartesian_task(
    target_frame_name=frame_name,
    target_object_name=parent,
    motion_type=motion_type,
    allow_tool_z_rotation=allow_tool_z_rotation,
    cone_opening_half_angle=cone_opening_half_angle,
    moving_frame_offset=moving_frame_offset,
    target_frame_offset=target_frame_offset,
    excluded_collision_pairs=excluded_collision_pairs,
    name=task_name or f"Move to {target_desc} ({motion_type})",
  )


def create_move_through_frames_task(
  robot: Robot,
  frame_names: Sequence[str],
  parent_object: str | None = None,
  *,
  config: AppConfig | None = None,
  motion_type: str | Sequence[str] = "ANY",
  target_frame_offset: (
    tuple[tuple[float, float, float], tuple[float, float, float, float]] | None
  ) = None,
  excluded_collision_pairs: Sequence[tuple[str, str]] | None = None,
  task_name: str | None = None,
) -> bt.Node:
  """Builds a task moving through multiple frames in a blended trajectory.

  Args:
      robot: Robot controller adapter.
      frame_names: Ordered sequence of target frame names on `parent_object`.
      parent_object: World object owning the target frames (e.g. 'root').
      config: Optional application configuration to resolve `parent_object`.
      motion_type: Trajectory interpolation mode ('ANY', 'LINEAR', or 'JOINT')
        or per-segment sequence of modes.
      target_frame_offset: Optional ((x, y, z), (qx, qy, qz, qw)) pose offset
        relative to the target frame(s).
      excluded_collision_pairs: Optional pairs of object names to exclude from
        collision checking during this motion segment.
      task_name: Optional custom name for the Behavior Tree task node.

  Returns:
      Configured SBL Behavior Tree Task node.
  """
  if not frame_names:
    raise ValueError("frame_names must not be empty.")
  parent = parent_object or (
    config.frames.parent_object if config is not None else "root"
  )

  if len(frame_names) == 1:
    m_type = motion_type if isinstance(motion_type, str) else motion_type[0]
    return create_move_to_frame_task(
      robot=robot,
      frame_name=frame_names[0],
      parent_object=parent,
      motion_type=m_type,
      target_frame_offset=target_frame_offset,
      excluded_collision_pairs=excluded_collision_pairs,
      task_name=task_name,
    )

  target_frames = [(parent, f) for f in frame_names]
  path_desc = " -> ".join(f"{parent}/{f}" for f in frame_names)
  base_name = task_name or f"Blended Move through {path_desc}"
  return robot.build_move_blended_cartesian_task(
    target_frames=target_frames,
    motion_type=motion_type,
    target_frame_offset=target_frame_offset,
    excluded_collision_pairs=excluded_collision_pairs,
    name=base_name,
  )


def create_compliant_touchdown_task(
  robot: Robot,
  direction: tuple[float, float, float] = (0.0, 0.0, 1.0),
  contact_force_newtons: float = 8.0,
  timeout_seconds: float = 40.0,
  task_name: str | None = None,
  touchdown: Touchdown | None = None,
  *,
  max_tries: int = 1,
  recovery_task: bt.Node | None = None,
  post_touchdown_task: bt.Node | None = None,
  fallback_task: bt.Node | None = None,
) -> bt.Node:
  """Builds a force-controlled compliant `move_to_contact` task with retry/fallback.

  In Gazebo simulation, `ai.intrinsic.move_to_contact` (`ActionId.STABILIZE`)
  can time out after `SETTLING_TIMEOUT_S = 2.0s` with error `10301`
  (`"Stabilize action timed out without making contact."`) either when an early
  force transient triggers `STABILIZE` during descent or when rigid-body contact
  forces fail to settle above `min_contact_force` once `JOINT_STOP` halts the
  arm at the surface.

  When `max_tries > 1`, the `move_to_contact` task is wrapped in `bt.Retry`
  (running `recovery_task`—such as re-approaching the unloaded standoff pose so
  `ActionId.TARE` executes in free space—between failed attempts). When
  `post_touchdown_task` is provided (e.g., a relative linear retract to relieve
  palm contact force) without `fallback_task`, it is sequenced after
  `move_to_contact` in a `bt.Sequence`. When `post_touchdown_task` is provided
  alongside `fallback_task`, the node uses `bt.Branch` with
  `bt.SubTreeCondition` on the contact node so that `post_touchdown_task` runs
  only after a real compliant contact succeeds (its failure propagates directly
  rather than triggering `fallback_task`), while exhausted contact retries
  execute `fallback_task` without running `post_touchdown_task`. When only
  `fallback_task` is provided, the node is wrapped in `bt.Fallback`.

  Args:
      robot: Robot controller adapter.
      direction: (x, y, z) search vector expressed in the moving tool frame.
      contact_force_newtons: Force threshold in Newtons that terminates motion.
      timeout_seconds: Maximum duration in seconds to search for contact.
      task_name: Optional custom name for the Behavior Tree task node.
      touchdown: Optional `Touchdown` parameters overriding individual fields.
      max_tries: Maximum number of `move_to_contact` attempts in `bt.Retry`
        (`<= 1` disables the `bt.Retry` wrapper).
      recovery_task: Optional recovery `bt.Node` executed between retry
        attempts (e.g., linear move back to the unloaded standoff pose).
      post_touchdown_task: Optional `bt.Node` executed immediately after
        `move_to_contact` succeeds (skipped when `fallback_task` runs).
      fallback_task: Optional fallback `bt.Node` executed if
        `move_to_contact` exhausts all retry attempts.

  Returns:
      Configured SBL Behavior Tree node (`bt.Branch`, `bt.Fallback`,
      `bt.Sequence`, `bt.Retry`, or `bt.Task`).
  """
  if touchdown is not None:
    direction = touchdown.direction
    contact_force_newtons = touchdown.force_n
    timeout_seconds = touchdown.timeout_s
  base_name = task_name or "Compliant Touchdown"
  contact_task = robot.build_move_to_contact_task(
    direction=direction,
    contact_force_newtons=contact_force_newtons,
    timeout_seconds=timeout_seconds,
    name=base_name,
  )
  primary_node: bt.Node = contact_task
  if max_tries > 1:
    retry_name = (
      f"{base_name} (Retry)"
      if fallback_task is not None or post_touchdown_task is not None
      else base_name
    )
    primary_node = bt.Retry(
      max_tries=max_tries,
      child=contact_task,
      recovery=recovery_task,
      name=retry_name,
    )
  if post_touchdown_task is not None and fallback_task is not None:
    return bt.Branch(
      if_condition=bt.SubTreeCondition(primary_node),
      then_child=post_touchdown_task,
      else_child=fallback_task,
      name=base_name,
    )
  if post_touchdown_task is not None:
    return bt.Sequence(
      name=base_name,
      children=[primary_node, post_touchdown_task],
    )
  if fallback_task is not None:
    return bt.Fallback(
      tries=[
        bt.Fallback.Try(condition=None, node=primary_node),
        bt.Fallback.Try(condition=None, node=fallback_task),
      ],
      name=base_name,
    )
  return primary_node


def create_relative_retract_task(
  robot: Robot,
  distance_meters: float,
  excluded_collision_pairs: Sequence[tuple[str, str]] | None = None,
  task_name: str | None = None,
) -> bt.Node:
  """Builds a relative Cartesian linear retract task along the tool -Z axis.

  Args:
      robot: Robot controller adapter.
      distance_meters: Magnitude in meters to retract along tool -Z.
      excluded_collision_pairs: Optional pairs of object names to exclude from
        collision checking during this motion segment.
      task_name: Optional custom name for the Behavior Tree task node.

  Returns:
      Configured SBL Behavior Tree Task node.
  """
  retract_distance = -abs(distance_meters)
  return robot.build_move_relative_cartesian_task(
    translation=(0.0, 0.0, retract_distance),
    motion_type="LINEAR",
    excluded_collision_pairs=excluded_collision_pairs,
    name=(
      task_name
      or f"Relative Retract ({abs(distance_meters) * 100:.1f} cm, -Z Tool)"
    ),
  )


def create_seated_approach_tasks(
  robot: Robot,
  frame_name: str,
  parent_object: str | None = None,
  *,
  touchdown: Touchdown,
  config: AppConfig | None = None,
  label: str,
  approach_frames: Sequence[str] = (),
  approach_motion_types: str | Sequence[str] = "ANY",
  excluded_collision_pairs: Sequence[tuple[str, str]] | None = None,
  retract_excluded_collision_pairs: Sequence[tuple[str, str]] | None = None,
  touchdown_max_tries: int = 2,
) -> list[bt.Node]:
  """Builds a standoff approach, resilient compliant touchdown, and optional lift.

  Wraps the compliant `move_to_contact` touchdown with retry and fallback:
  1. Primary contact (`bt.Retry`, `max_tries=touchdown_max_tries`): Executes
     `move_to_contact` along `+Z` tool. If an attempt fails (such as Gazebo's
     `STABILIZE` timeout `"Stabilize action timed out without making contact."`),
     the retry `recovery` node moves linearly back to the unloaded standoff pose
     (`-touchdown.standoff_m`) so the F/T sensor is tared in free space before
     retrying `move_to_contact`. When `touchdown.retract_after_m > 0.0`, the
     node uses `bt.Branch` (`bt.SubTreeCondition` on the retry node) so the
     relative linear `-Z` retract runs immediately after contact succeeds (its
     failure propagates rather than triggering fallback) and is skipped when
     the fallback runs.
  2. Fallback branch (`bt.Branch` else child when `retract_after_m > 0.0`, or
     `bt.Fallback` otherwise): If `move_to_contact` still times out after all
     retry attempts in simulation, executes a linear Cartesian move to the
     seated contact pose on `parent/frame_name` so the cycle can recover and
     proceed reliably.

  Args:
      robot: Robot controller adapter.
      frame_name: Target contact frame name on `parent_object`.
      parent_object: World object owning the target frame (e.g. 'root').
      touchdown: Compliant contact and retract parameters.
      config: Optional application configuration to resolve `parent_object`.
      label: Descriptive prefix for generated Behavior Tree task names.
      approach_frames: Optional intermediate frames blended prior to standoff.
      approach_motion_types: Motion type string (e.g. `'ANY'` or `'LINEAR'`,
        applied to every frame in `approach_frames`) or per-frame sequence of
        motion types for `approach_frames`. The final segment into `frame_name`
        standoff always uses `'LINEAR'`.
      excluded_collision_pairs: Optional pairs of object names to exclude from
        collision checking during the approach, retry recovery, and fallback
        segments.
      retract_excluded_collision_pairs: Optional pairs of object names to
        exclude during the retract segment (e.g. when grasped).
      touchdown_max_tries: Number of `move_to_contact` attempts before falling
        back to the linear seat task.

  Returns:
      Ordered list of SBL Behavior Tree nodes.
  """
  parent = parent_object or (
    config.frames.parent_object if config is not None else "root"
  )
  standoff_offset = (
    (0.0, 0.0, -float(touchdown.standoff_m)),
    (0.0, 0.0, 0.0, 1.0),
  )
  if approach_frames:
    motion_types = (
      [approach_motion_types] * len(approach_frames)
      if isinstance(approach_motion_types, str)
      else list(approach_motion_types)
    )
    motion_types.append("LINEAR")
    approach_task = create_move_through_frames_task(
      robot=robot,
      frame_names=[*approach_frames, frame_name],
      parent_object=parent,
      motion_type=motion_types,
      target_frame_offset=standoff_offset,
      excluded_collision_pairs=excluded_collision_pairs,
      task_name=(
        f"{label}: Blended Approach to Standoff ({parent}/{frame_name})"
      ),
    )
  else:
    approach_task = create_move_to_frame_task(
      robot=robot,
      frame_name=frame_name,
      parent_object=parent,
      motion_type="LINEAR",
      target_frame_offset=standoff_offset,
      excluded_collision_pairs=excluded_collision_pairs,
      task_name=(
        f"{label}: Linear Approach to Standoff ({parent}/{frame_name})"
      ),
    )

  reapproach_standoff_task = create_move_to_frame_task(
    robot=robot,
    frame_name=frame_name,
    parent_object=parent,
    motion_type="LINEAR",
    target_frame_offset=standoff_offset,
    excluded_collision_pairs=excluded_collision_pairs,
    task_name=f"{label}: Re-approach Standoff ({parent}/{frame_name})",
  )

  fallback_z_offset = 0.0
  if touchdown.retract_after_m == 0.0 and config is not None:
    fallback_z_offset = round(
      -(
        float(touchdown.standoff_m)
        - float(config.cycle.standoff_distance_meters)
      ),
      6,
    )
  fallback_offset = (
    ((0.0, 0.0, fallback_z_offset), (0.0, 0.0, 0.0, 1.0))
    if abs(fallback_z_offset) > 1e-9
    else None
  )
  fallback_seat_task = create_move_to_frame_task(
    robot=robot,
    frame_name=frame_name,
    parent_object=parent,
    motion_type="LINEAR",
    target_frame_offset=fallback_offset,
    excluded_collision_pairs=excluded_collision_pairs,
    task_name=f"{label}: Fallback Linear Seat ({parent}/{frame_name})",
  )

  retract_task = (
    create_relative_retract_task(
      robot=robot,
      distance_meters=touchdown.retract_after_m,
      excluded_collision_pairs=retract_excluded_collision_pairs
      or excluded_collision_pairs,
      task_name=(
        f"{label}: Linear Retract"
        f" ({touchdown.retract_after_m * 100:.1f} cm, -Z Tool)"
      ),
    )
    if touchdown.retract_after_m > 0.0
    else None
  )

  return [
    approach_task,
    create_compliant_touchdown_task(
      robot=robot,
      touchdown=touchdown,
      task_name=f"{label}: Compliant Touchdown (+Z Tool)",
      max_tries=touchdown_max_tries,
      recovery_task=reapproach_standoff_task,
      post_touchdown_task=retract_task,
      fallback_task=fallback_seat_task,
    ),
  ]
