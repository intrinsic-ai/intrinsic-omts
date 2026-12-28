# Copyright 2026 Intrinsic Innovation LLC
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     https://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""TEST ONLY (DO NOT MERGE TO MAIN): Perception-free motion planning test BT.

Builds a standalone Behavior Tree that exercises Cartesian PTP, blended
multi-waypoint transits, relative linear Cartesian moves, and optional
joint-space return moves without requiring `OrbbecVision` or a pose estimator.
"""

import math
from collections.abc import Sequence

from intrinsic.solutions import behavior_tree as bt

from src.behaviors.motions import (
  create_move_through_frames_task,
  create_move_to_frame_task,
  create_relative_retract_task,
)
from src.core.config import AppConfig
from src.hardware.robot import Robot


def build_motion_planning_test_behavior_tree(
  robot: Robot,
  config: AppConfig,
  *,
  start_joint_positions: Sequence[float] | None = None,
  linear_offset_m: float = 0.04,
  num_cycles: int = 1,
  tree_name: str = "TEST ONLY: MoveIt Motion Planning E2E",
) -> bt.BehaviorTree:
  """Builds a perception-free Behavior Tree exercising all arm motion modes.

  Stages per cycle:
  1. Single-target Cartesian move (`ANY`) to `config.frames.view_frame`.
  2. Blended Cartesian transit (`ANY`) through `[transit_frame,
     machine_approach_frame]` (or direct move to `machine_approach_frame` when
     `transit_frame` is unset, as on `lab_bb_01`).
  3. Relative linear Cartesian move (`LINEAR`) `-linear_offset_m` then
     `+linear_offset_m` along the tool Z axis.
  4. Return Cartesian move (`ANY`) to `config.frames.view_frame`.
  5. Optional joint-space return (`JOINT`) to `start_joint_positions` when
     provided.

  Args:
      robot: Robot adapter configured with the target motion backend.
      config: Validated cell configuration providing static frame names.
      start_joint_positions: Optional collision-free joint positions to return
        to at the end of each cycle.
      linear_offset_m: Positive tool-Z translation magnitude in meters for the
        relative linear Cartesian check.
      num_cycles: Number of cycles to execute (`1` = single sequence, `> 1` =
        finite `bt.Loop`, `<= 0` = continuous `bt.Loop`).
      tree_name: Display name for the Behavior Tree.

  Returns:
      Executable SBL `bt.BehaviorTree` instance.

  Raises:
      ValueError: If `linear_offset_m` is not strictly positive.
  """
  if not math.isfinite(linear_offset_m) or linear_offset_m <= 0.0:
    raise ValueError(
      f"linear_offset_m must be finite and positive, got {linear_offset_m}."
    )

  parent_object = config.frames.parent_object
  transit_frames = [config.frames.machine_approach_frame]
  if config.frames.transit_frame:
    transit_frames.insert(0, config.frames.transit_frame)
  transit_task_name = (
    f"2. Blended Transit ({' -> '.join(transit_frames)})"
    if len(transit_frames) > 1
    else f"2. Cartesian Move to {transit_frames[0]}"
  )

  offset_mm = round(linear_offset_m * 1000.0)
  children: list[bt.Node] = [
    create_move_to_frame_task(
      robot=robot,
      frame_name=config.frames.view_frame,
      parent_object=parent_object,
      motion_type="ANY",
      task_name=f"1. Cartesian Move to {config.frames.view_frame}",
    ),
    create_move_through_frames_task(
      robot=robot,
      frame_names=transit_frames,
      parent_object=parent_object,
      motion_type="ANY",
      task_name=transit_task_name,
    ),
    create_relative_retract_task(
      robot=robot,
      distance_meters=linear_offset_m,
      task_name=f"3a. Linear Retract (-{offset_mm} mm tool Z)",
    ),
    robot.build_move_relative_cartesian_task(
      translation=(0.0, 0.0, float(linear_offset_m)),
      motion_type="LINEAR",
      name=f"3b. Linear Return (+{offset_mm} mm tool Z)",
    ),
    create_move_to_frame_task(
      robot=robot,
      frame_name=config.frames.view_frame,
      parent_object=parent_object,
      motion_type="ANY",
      task_name=f"4. Return Cartesian Move to {config.frames.view_frame}",
    ),
  ]

  if start_joint_positions is not None:
    children.append(
      robot.build_move_joint_task(
        joint_target=[float(j) for j in start_joint_positions],
        name="5. Joint Return to Start Pose",
      )
    )

  cycle_sequence = bt.Sequence(
    name="Motion Planning Test Cycle",
    children=children,
  )

  root_node: bt.Node
  if num_cycles > 1:
    root_node = bt.Loop(
      max_times=num_cycles,
      do_child=cycle_sequence,
      name=f"Motion Planning Test Loop ({num_cycles} cycles)",
    )
  elif num_cycles <= 0:
    root_node = bt.Loop(
      max_times=0,
      do_child=cycle_sequence,
      name="Continuous Motion Planning Test Loop",
    )
  else:
    root_node = cycle_sequence

  return bt.BehaviorTree(name=tree_name, root=root_node)
