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

"""Dynamic frame shifting for return infeed positioning."""

from typing import Any


def randomize_placement_frame(context: Any, params: Any) -> None:
  """Moves the return frames to a random pose around the configured center.

  X, Y and the tool yaw are drawn around `return_center_x`, `return_center_y`
  and `return_center_rz_degrees`. Only Z and the tilt come from the current
  frame, so a draw never builds on an earlier return or retry, and the wrist
  stays near the yaw chosen for the cell.

  Args:
      context: SBL BT PythonScript execution context providing `object_world`.
      params: Dynamic parameters protobuf containing shift configuration.
  """
  import math
  import random

  from intrinsic.math.python import data_types

  def draw(bound: float) -> float:
    # The largest of five samples, so placements spread toward the bounds.
    half = bound / 2.0
    return max([random.uniform(-half, half) for _ in range(5)], key=abs)

  world = context.object_world
  parent_obj = getattr(
    world, params.parent_object, getattr(world, "root", None)
  )
  x = params.return_center_x + draw(params.return_bounds_x)
  y = params.return_center_y + draw(params.return_bounds_y)
  yaw = math.radians(
    params.return_center_rz_degrees + draw(params.return_bounds_rz_degrees)
  )

  frame_node = getattr(parent_obj, params.frame_name)
  frame = world.get_transform(parent_obj, frame_node)
  tool_x = frame.matrix4x4()[:3, 0]
  rot = (
    data_types.Rotation3.from_euler_angles(
      rpy_radians=[0, 0, yaw - math.atan2(tool_x[1], tool_x[0])]
    )
    * frame.rotation
  )
  nodes = [(frame_node, frame)]
  grasp_frame_name = getattr(params, "grasp_frame_name", None)
  if grasp_frame_name and grasp_frame_name != params.frame_name:
    grasp_node = getattr(parent_obj, grasp_frame_name, None)
    if grasp_node is not None:
      nodes.append((grasp_node, world.get_transform(parent_obj, grasp_node)))
  for node, pose in nodes:
    world.update_transform(
      node_a=parent_obj,
      node_b=node,
      a_t_b=data_types.Pose3(rot, [x, y, float(pose.translation[2])]),
    )


def update_mesh_return_frames(context: Any, params: Any) -> None:
  """Solves return tool poses from the desired part pose and current grip (SI)."""
  from intrinsic.math.python import data_types

  world = context.object_world
  workpiece = world.get_object(params.workpiece_object_name)
  tool = world.get_frame(params.tool_frame_name, params.tool_object_name)
  target = world.get_frame(f"{params.grasp_frame_name}_workpiece", "root")
  # world_T_tool = desired_world_T_part * current_part_T_tool.
  world_t_tool = world.get_transform(world.root, target) * world.get_transform(
    workpiece, tool
  )
  pregrasp = world_t_tool * data_types.Pose3(
    translation=[0, 0, -params.pregrasp_distance_m]
  )
  for name, pose in (
    (f"{params.grasp_frame_name}_return", world_t_tool),
    (f"{params.pregrasp_frame_name}_return", pregrasp),
  ):
    if name in world.root.frame_names:
      world.update_transform(
        node_a=world.root, node_b=world.get_frame(name, "root"), a_t_b=pose
      )
    else:
      world.create_frame(
        frame_name=name, parent=world.root, parent_t_frame=pose
      )
