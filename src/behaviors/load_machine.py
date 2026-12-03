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

"""CNC machine loading and fixturing subtree."""

import dataclasses

from intrinsic.solutions import behavior_tree as bt

from src.behaviors.motions import (
  create_move_through_frames_task,
  create_seated_approach_tasks,
)
from src.core.config import AppConfig
from src.hardware.grasping import GraspPlannerInterface, plans_exact_contacts
from src.hardware.gripper import GripperInterface
from src.hardware.machine import CncMachineInterface
from src.hardware.robot import Robot


def build_load_machine_subtree(
  robot: Robot,
  gripper: GripperInterface,
  machine: CncMachineInterface | None,
  config: AppConfig,
  grasp_planner: GraspPlannerInterface | None = None,
) -> bt.Node:
  """Builds the Behavior Tree subtree for loading raw stock into the CNC machine.

  Sequence:
  1. If `machine` is provided, ensure CNC door and vise are open prior to entry.
  2. Blended transit to `preplace_vise_frame` (`[transit_frame,
     machine_approach_frame, preplace_vise_frame]`) with segment-scoped vise
     collision exclusions.
  3. Approach `place_vise_frame` standoff (`LINEAR`) and seat part into vise via
     compliant touchdown along tool +Z (`create_seated_approach_tasks` with
     `config.load_touchdown`, stripping the pre-close pick retract offset when
     `grasp_planner` plans exact contacts).
  4. Open gripper to release part, detach workpiece entity from gripper in the
     belief world, and execute blended exit (`[preplace_vise_frame,
     machine_approach_frame]`, `["LINEAR", "ANY"]`) with vise collision
     exclusions.
  5. If `machine` is provided, clamp CNC vise after the gripper has cleared so
     the symmetrical jaws self-center the free workpiece without side-loading
     the arm or locking in perception/pick offsets.

  Args:
      robot: Robot controller adapter.
      gripper: End-effector gripper adapter.
      machine: Optional CNC machine adapter (`None` when cell has no CNC).
      config: Validated application configuration dataclass.
      grasp_planner: Optional grasp planner active for the cycle. Exact-contact
        mesh planners skip the pre-close pick retract, so `load_touchdown`
        uses only `standoff_distance_meters` without a fallback seat lift.

  Returns:
      Behavior tree sequence executing machine loading and fixturing.
  """
  parent_object = config.frames.parent_object
  machine_approach_frame_name = config.frames.machine_approach_frame
  preplace_vise_frame_name = config.frames.preplace_vise_frame
  place_vise_frame_name = config.frames.place_vise_frame
  transit_frame_name = config.frames.transit_frame
  workpiece_object_name = config.cycle.workpiece_id
  vise_object_name = (
    config.machine.vise_object_name if config.machine is not None else None
  )
  vise_collision_pairs = (
    [
      (workpiece_object_name, vise_object_name),
      (config.robot.tool_object_name, vise_object_name),
      (config.robot.tool_object_name, workpiece_object_name),
    ]
    if vise_object_name
    else [
      (config.robot.tool_object_name, workpiece_object_name),
    ]
  )
  if not vise_object_name and config.robot.enclosure_object_name:
    vise_collision_pairs.extend(
      [
        (config.robot.enclosure_object_name, workpiece_object_name),
        (config.robot.tool_object_name, config.robot.enclosure_object_name),
      ]
    )

  entry_frames = [
    machine_approach_frame_name,
    preplace_vise_frame_name,
  ]
  if transit_frame_name:
    entry_frames.insert(0, transit_frame_name)

  tasks: list[bt.Node] = []
  if machine is not None:
    tasks.extend(
      [
        machine.build_open_door_task(name="Ensure CNC Door Open"),
        machine.build_open_vise_task(name="Ensure CNC Vise Open"),
      ]
    )

  touchdown = config.load_touchdown
  if plans_exact_contacts(grasp_planner):
    # Mesh picks close at the planned pose without the pre-close pick retract,
    # so loading needs no extra standoff or fallback lift.
    touchdown = dataclasses.replace(
      touchdown, standoff_m=config.cycle.standoff_distance_meters
    )

  tasks.extend(
    create_seated_approach_tasks(
      robot=robot,
      frame_name=place_vise_frame_name,
      parent_object=parent_object,
      touchdown=touchdown,
      config=config,
      label="Load Vise",
      approach_frames=entry_frames,
      approach_motion_types="ANY",
      excluded_collision_pairs=vise_collision_pairs,
    )
  )

  exit_frames = [
    preplace_vise_frame_name,
    machine_approach_frame_name,
  ]
  tasks.extend(
    [
      gripper.build_open_task(name="Release Part in Vise"),
      robot.build_detach_object_task(
        object_name=workpiece_object_name,
        name=f"Detach {workpiece_object_name} from Gripper",
      ),
      create_move_through_frames_task(
        robot=robot,
        frame_names=exit_frames,
        parent_object=parent_object,
        config=config,
        motion_type=["LINEAR", "ANY"],
        excluded_collision_pairs=vise_collision_pairs,
        task_name=f"Blended Exit from Vise ({' -> '.join(exit_frames)})",
      ),
    ]
  )

  if machine is not None:
    tasks.append(machine.build_close_vise_task(name="Clamp CNC Vise"))

  return bt.Sequence(name="2. Load Machine Subtree", children=tasks)
