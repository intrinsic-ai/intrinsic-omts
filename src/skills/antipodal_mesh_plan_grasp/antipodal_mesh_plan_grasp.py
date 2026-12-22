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

"""Skill that plans a mesh grasp and checks it with the motion planner."""

import dataclasses

import grpc
import numpy as np
from absl import logging
from intrinsic.geometry.proto import geometry_service_pb2
from intrinsic.icon.proto import joint_space_pb2
from intrinsic.math.python import data_types, proto_conversion
from intrinsic.motion_planning import motion_planner_client
from intrinsic.motion_planning.proto import motion_target_pb2
from intrinsic.motion_planning.proto.v1 import (
  motion_specification_pb2,
  robot_specification_pb2,
)
from intrinsic.skills.proto import footprint_pb2
from intrinsic.skills.python import skill_interface
from intrinsic.world.proto import collision_settings_pb2

from src.grasping import candidates
from src.grasping import params as params_lib
from src.skills.antipodal_mesh_plan_grasp import antipodal_mesh_plan_grasp_pb2
from src.utils.math_utils import create_transform_node_ref

# Status code for "no candidate passed the motion planner checks".
NO_FEASIBLE_GRASP = 10400

# Object World name for the geometry an entity is rendered with.
_VISUAL_GEOMETRY = "Intrinsic_Visual"

# A half-turn about tool-local Z exchanges the jaws without moving the TCP.
_JAW_SWAP = np.diag([-1.0, -1.0, 1.0, 1.0])


def _value(params, field, default):
  return getattr(params, field) if params.HasField(field) else default


_JAW_FIELDS = ("jaw_min_width_m", "jaw_max_width_m", "jaw_contact_depth_m")


def _gripper(params):
  """Returns the jaw geometry from the params; there is no default gripper."""
  missing = [field for field in _JAW_FIELDS if not params.HasField(field)]
  if missing:
    raise ValueError(f"Missing gripper jaw parameter(s): {', '.join(missing)}.")
  return candidates.GripperModel(
    min_width_m=params.jaw_min_width_m,
    max_width_m=params.jaw_max_width_m,
    contact_depth_m=params.jaw_contact_depth_m,
    pad_width_m=_value(params, "jaw_pad_width_m", 0.0),
    pad_overhang_m=_value(params, "jaw_pad_overhang_m", 0.0),
    finger_thickness_m=_value(params, "jaw_finger_thickness_m", 0.0),
    finger_reach_m=_value(params, "jaw_finger_reach_m", 0.0),
  )


def _matrix(transform):
  """Returns a GeometricTransform as a 4x4 matrix."""
  if transform.HasField("matrix4d"):
    return proto_conversion.ndarray_from_matrix_proto(transform.matrix4d)
  matrix = np.eye(4)
  if transform.HasField("trs"):
    trs = transform.trs
    rpy = trs.rotation_rpy
    matrix[:3, :3] = data_types.Rotation3.from_euler_angles(
      rpy_radians=[rpy.r, rpy.p, rpy.y]
    ).matrix3x3()
    if trs.HasField("scale"):
      matrix[:3, :3] *= [trs.scale.x, trs.scale.y, trs.scale.z]
    matrix[:3, 3] = [trs.translation.x, trs.translation.y, trs.translation.z]
  return matrix


def workpiece_mesh(
  workpiece, geometry_service, max_triangles=params_lib.MAX_TRIANGLES
):
  """Returns the visual mesh of an Object World object in its own frame."""
  proto = workpiece.proto
  vertices, triangles = [], []
  for entity in proto.entities.values():
    named = entity.geometry_component.named_geometries
    if _VISUAL_GEOMETRY not in named:
      continue
    object_t_entity = np.eye(4)
    link = entity
    while link.id != proto.root_entity_id:
      parent_t_link = proto_conversion.pose_from_proto(link.parent_t_this)
      object_t_entity = parent_t_link.matrix4x4() @ object_t_entity
      link = proto.entities[link.parent_id]
    for shape in named[_VISUAL_GEOMETRY].named_geometries.values():
      inline = shape.geometry.inline_geometry_data
      if shape.geometry.HasField("geo_ref"):
        inline = geometry_service.GetGeometry(
          geometry_service_pb2.GetGeometryRequest(
            geometry_storage_refs=shape.geometry.geo_ref
          )
        ).inline_geometry
      if not inline.exact_geometry.HasField("triangle_mesh"):
        raise ValueError(
          f"{proto.name} has a visual geometry that is not a mesh."
        )
      mesh = inline.exact_geometry.triangle_mesh
      object_t_shape = object_t_entity @ _matrix(shape.ref_t_shape)
      points = np.reshape(mesh.vertices, (-1, 3))
      triangles.append(
        np.reshape(mesh.faces, (-1, 3)) + sum(map(len, vertices))
      )
      vertices.append(points @ object_t_shape[:3, :3].T + object_t_shape[:3, 3])
  if not vertices:
    raise ValueError(f"{proto.name} has no visual mesh.")
  return candidates.validate_mesh(
    np.concatenate(vertices),
    np.concatenate(triangles),
    max_triangles=max_triangles,
  )


class AntipodalMeshPlanGrasp(skill_interface.Skill):
  """Plans a top-down mesh grasp and writes it to the grasp frames."""

  def get_footprint(self, request, context):
    del request, context
    return footprint_pb2.Footprint(lock_the_universe=True)

  def execute(self, request, context):
    params = request.params
    gripper = _gripper(params)
    search = candidates.SearchParams(
      **{
        field: getattr(params, field)
        for field in params_lib.SEARCH_FIELDS
        if params.HasField(field)
      }
    )
    world = context.object_world
    root = world.root
    workpiece = world.get_object(params.workpiece_object)
    world_t_object = world.get_transform(root, workpiece).matrix4x4()
    world_t_tool = world.get_transform(
      root, world.get_frame(params.tool_frame, params.tool_object)
    ).matrix4x4()

    vertices, triangles = workpiece_mesh(
      workpiece, context.geometry_service, max_triangles=search.max_triangles
    )
    logging.info(
      "Workpiece mesh: %d triangles, extent %s m.",
      len(triangles),
      np.ptp(vertices, axis=0).round(4),
    )
    found = candidates.top_down_grasps(
      vertices,
      triangles,
      world_t_object,
      gripper,
      pregrasp_distance_m=_value(params, "pregrasp_distance_m", 0.1),
      max_tilt_deg=_value(params, "max_approach_tilt_deg", 10.0),
      edge_margin_m=_value(params, "contact_edge_margin_m", 0.005),
      preferred_jaw_axis=world_t_tool[:3, 0],
      search=search,
    )
    settings = collision_settings_pb2.CollisionSettings(
      minimum_margin=_value(params, "collision_margin_m", 0.002)
    )
    # As in Core's motion planning skills: prefer the resolved service.
    planner = None
    if params.HasField("motion_planner_service"):
      planner = motion_planner_client.get_motion_planner_service_asset_client(
        world.world_id, params.motion_planner_service
      )
    planner = planner or context.motion_planner
    for index, candidate in enumerate(found, 1):
      if not self._feasible(planner, params, candidate, settings):
        candidate = dataclasses.replace(
          candidate,
          grasp=candidate.grasp @ _JAW_SWAP,
          pregrasp=candidate.pregrasp @ _JAW_SWAP,
        )
        if not self._feasible(planner, params, candidate, settings):
          continue
        logging.info(
          "Mesh grasp %d reachable only with the jaws swapped.", index
        )
      grasp = data_types.Pose3.from_matrix4x4(candidate.grasp)
      for frame, parent_frame, transform in (
        (params.grasp_frame, None, grasp),
        (
          params.pregrasp_frame,
          None,
          data_types.Pose3.from_matrix4x4(candidate.pregrasp),
        ),
        # Parenting to the grasp preserves the intended part pose under return shifts.
        (
          f"{params.grasp_frame}_workpiece",
          params.grasp_frame,
          grasp.inverse() * data_types.Pose3.from_matrix4x4(world_t_object),
        ),
      ):
        parent = world.get_frame(parent_frame, "root") if parent_frame else root
        if frame in root.frame_names:
          # Named explicitly: the world service does not infer it for a frame
          # parented to another frame, such as the `_workpiece` frame.
          node = world.get_frame(frame, "root")
          world.update_transform(
            node_a=parent, node_b=node, a_t_b=transform, node_to_update=node
          )
        else:
          world.create_frame(
            frame_name=frame, parent=parent, parent_t_frame=transform
          )
      logging.info(
        "Selected mesh grasp %d of %d (width %.4f m).",
        index,
        len(found),
        candidate.width_m,
      )
      return antipodal_mesh_plan_grasp_pb2.AntipodalMeshPlanGraspResult(
        width_m=candidate.width_m,
        num_candidates=len(found),
        num_checked=index,
      )
    raise skill_interface.SkillError(
      NO_FEASIBLE_GRASP,
      f"None of the {len(found)} checked mesh grasps "
      "is reachable without collision.",
    )

  def _feasible(self, planner, params, candidate, settings):
    """Solves pregrasp IK and plans the collision-checked linear grasp approach."""
    tool = create_transform_node_ref(params.tool_object, params.tool_frame)
    root = create_transform_node_ref("root")
    target = motion_target_pb2.CartesianMotionTarget(
      tool=tool,
      frame=root,
      offset=proto_conversion.pose_to_proto(
        data_types.Pose3.from_matrix4x4(candidate.pregrasp)
      ),
    )
    try:
      result = planner.compute_ik(
        params.robot_object,
        target,
        options=motion_planner_client.IKOptions(
          max_num_solutions=1, collision_settings=settings
        ),
      )
    except grpc.RpcError as error:
      logging.info("Mesh grasp IK failed: %s %s", error.code(), error.details())
      return False
    if not result.solutions:
      return False
    robot = robot_specification_pb2.RobotSpecification(
      start_configuration=joint_space_pb2.JointVec(joints=result.solutions[0])
    )
    robot.robot_reference.object_id.by_name.object_name = params.robot_object
    segment = motion_specification_pb2.MotionSegment(
      motion_type=motion_specification_pb2.MotionSegment.LINEAR,
      collision_settings=settings,
    )
    segment.target.cartesian_pose.moving_frame.CopyFrom(tool)
    segment.target.cartesian_pose.target_frame.CopyFrom(root)
    segment.target.cartesian_pose.target_frame_offset.CopyFrom(
      proto_conversion.pose_to_proto(
        data_types.Pose3.from_matrix4x4(candidate.grasp)
      )
    )
    try:
      response = planner.plan_path(
        robot,
        motion_specification_pb2.MotionSpecification(motion_segments=[segment]),
      )
    except grpc.RpcError as error:
      logging.info(
        "Mesh grasp approach failed: %s %s", error.code(), error.details()
      )
      return False
    return bool(response.path.waypoints)
