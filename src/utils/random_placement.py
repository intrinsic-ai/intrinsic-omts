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


def save_unshifted_placement_frames(context: Any, params: Any) -> None:
  """Saves the return frames as `<frame>_unshifted` siblings.

  `randomize_placement_frame` samples around these saved poses, so repeated
  samples (for example retries after an unreachable pose) do not add up.

  Args:
      context: SBL BT PythonScript execution context providing `object_world`.
      params: Dynamic parameters protobuf with `parent_object`, `frame_name` and
        optional `grasp_frame_name`.
  """
  world = context.object_world
  parent_obj = getattr(
    world, params.parent_object, getattr(world, "root", None)
  )
  names = [params.frame_name]
  grasp_frame_name = getattr(params, "grasp_frame_name", None)
  if grasp_frame_name and grasp_frame_name != params.frame_name:
    names.append(grasp_frame_name)
  for name in names:
    pose = world.get_transform(parent_obj, getattr(parent_obj, name))
    saved_name = name + "_unshifted"
    if saved_name in parent_obj.frame_names:
      world.update_transform(
        node_a=parent_obj, node_b=getattr(parent_obj, saved_name), a_t_b=pose
      )
    else:
      world.create_frame(
        frame_name=saved_name, parent=parent_obj, parent_t_frame=pose
      )


def randomize_placement_frame(context: Any, params: Any) -> None:
  """Shifts the return frame to a random position within a bounding box centered at a fixed position.

  Z and orientation come from the `<frame>_unshifted` frames written by
  `save_unshifted_placement_frames`, so each call draws a fresh sample.

  Args:
      context: SBL BT PythonScript execution context providing `object_world`.
      params: Dynamic parameters protobuf containing shift configuration.
  """
  parent_object = params.parent_object
  frame_name = params.frame_name
  return_center_x = params.return_center_x
  return_center_y = params.return_center_y
  return_bounds_x = params.return_bounds_x
  return_bounds_y = params.return_bounds_y
  return_bounds_rz_degrees = params.return_bounds_rz_degrees
  grasp_frame_name = getattr(params, "grasp_frame_name", None)
  import math
  import random

  from intrinsic.math.python import data_types

  world = context.object_world
  parent_obj = getattr(world, parent_object, getattr(world, "root", None))
  frame_node = getattr(parent_obj, frame_name)

  # Z and orientation of the frame before any shift.
  parent_t_frame = world.get_transform(
    parent_obj, getattr(parent_obj, frame_name + "_unshifted")
  )
  pos = parent_t_frame.translation
  rot = parent_t_frame.rotation

  # Calculate random offsets within bounds
  half_bound_x = return_bounds_x / 2.0
  half_bound_y = return_bounds_y / 2.0

  shift_x = max(
    [random.uniform(-half_bound_x, half_bound_x) for _ in range(5)], key=abs
  )
  shift_y = max(
    [random.uniform(-half_bound_y, half_bound_y) for _ in range(5)], key=abs
  )

  # Apply random shift to the fixed center position
  new_x = return_center_x + shift_x
  new_y = return_center_y + shift_y
  new_z = float(pos[2])

  # Calculate random rotation around Z-axis
  half_bound_rz = return_bounds_rz_degrees / 2.0
  shift_rz_degrees = max(
    [random.uniform(-half_bound_rz, half_bound_rz) for _ in range(5)], key=abs
  )
  shift_rz_radians = math.radians(shift_rz_degrees)

  shift_rotation = data_types.Rotation3.from_euler_angles(
    rpy_radians=[0, 0, shift_rz_radians]
  )

  new_rot = shift_rotation * rot
  new_pose = data_types.Pose3(new_rot, [new_x, new_y, new_z])
  world.update_transform(node_a=parent_obj, node_b=frame_node, a_t_b=new_pose)

  if grasp_frame_name and grasp_frame_name != frame_name:
    grasp_node = getattr(parent_obj, grasp_frame_name, None)
    if grasp_node is not None:
      parent_t_grasp = world.get_transform(
        parent_obj, getattr(parent_obj, grasp_frame_name + "_unshifted")
      )
      grasp_z = float(parent_t_grasp.translation[2])
      grasp_pose = data_types.Pose3(new_rot, [new_x, new_y, grasp_z])
      world.update_transform(
        node_a=parent_obj, node_b=grasp_node, a_t_b=grasp_pose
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
