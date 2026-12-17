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

"""Vision and 3D camera hardware interfaces and Orbbec SBL implementation."""

import abc
from unittest import mock

from intrinsic.assets import id_utils
from intrinsic.perception.proto.v1 import pose_estimator_id_pb2
from intrinsic.solutions import behavior_tree as bt
from intrinsic.solutions import deployments, provided
from intrinsic.solutions import proto_building as pb

from src.core.config import VisionConfig
from src.utils.dynamic_frame_calculator import (
  calculate_and_update_dynamic_frames,
)
from src.utils.script_utils import create_dwell_task, load_python_script


def _get_camera_resource(
  solution: deployments.Solution,
  camera_name: str,
) -> provided.ResourceHandle:
  """Resolves the camera resource handle from solution resources."""
  if isinstance(solution.resources, dict) and camera_name in solution.resources:
    return solution.resources[camera_name]
  try:
    return solution.resources[camera_name]
  except (KeyError, AttributeError, TypeError) as exc:
    raise ValueError(
      f"Camera resource '{camera_name}' not found in solution resources."
    ) from exc


def _get_perception_resource(
  solution: deployments.Solution,
  service_name: str,
) -> provided.ResourceHandle:
  """Resolves the perception service resource handle from solution resources."""
  if (
    isinstance(solution.resources, dict) and service_name in solution.resources
  ):
    return solution.resources[service_name]
  try:
    return solution.resources[service_name]
  except (KeyError, AttributeError, TypeError) as exc:
    raise ValueError(
      f"Perception service resource '{service_name}' not found in solution resources."
    ) from exc


class VisionInterface(abc.ABC):
  """Abstract interface for perception acquisition and pose estimation."""

  @abc.abstractmethod
  def build_capture_image_task(self, name: str | None = None) -> bt.Node:
    """Builds a task to trigger camera image acquisition."""
    raise NotImplementedError

  @abc.abstractmethod
  def build_perception_and_spawn_task(
    self,
    approach_offset_z: float,
    parent_object: str,
    pregrasp_frame_name: str,
    grasp_frame_name: str,
    tool_object_name: str,
    tool_frame_name: str,
    publish_grasp_frames: bool = True,
    max_tries: int = 3,
    retry_delay_sec: float = 1.0,
    name: str | None = None,
  ) -> bt.Node:
    """Builds a composite task to capture RGB-D, estimate 6D poses, and update world frames."""
    raise NotImplementedError


class OrbbecVision(VisionInterface):
  """Orbbec 3D camera perception adapter using Intrinsic Core SBL perception skills."""

  def __init__(
    self,
    solution: deployments.Solution,
    config: VisionConfig,
    log_debug_data: bool = True,
  ) -> None:
    """Initializes the Orbbec 3D vision adapter.

    Args:
        solution: Connected SBL deployment instance.
        config: Scoped VisionConfig defining camera, estimator, and sensor IDs.
        log_debug_data: Whether to log debug point clouds and images in SBL.
    """
    self._solution = solution
    self._camera_name = config.camera_name
    self._perception_service_name = config.perception_service_name
    self._pose_estimator_id = config.pose_estimator_id
    self._scene_object_id = config.scene_object_id
    self._sensor_ids = list(config.sensor_ids)
    self._pose_in_root_frame = config.pose_in_root_frame
    self._min_num_instances = config.min_num_instances
    self._min_safe_z = config.min_safe_z
    self._log_debug_data = log_debug_data

    # Resolve resource handles strictly by configured name
    self._camera_resource = _get_camera_resource(solution, config.camera_name)
    self._perception_resource = _get_perception_resource(
      solution, config.perception_service_name
    )

  def build_capture_image_task(self, name: str | None = None) -> bt.Node:
    """Builds a single image capture task."""
    task_name = name or f"Capture Image ({self._camera_name})"
    action = self._solution.skills.ai.intrinsic.capture_images(
      camera=self._camera_resource,
      sensor_ids=self._sensor_ids,
      log_debug_data=self._log_debug_data,
    )
    return bt.Task(action=action, name=task_name)

  def build_perception_and_spawn_task(
    self,
    approach_offset_z: float,
    parent_object: str,
    pregrasp_frame_name: str,
    grasp_frame_name: str,
    tool_object_name: str,
    tool_frame_name: str,
    publish_grasp_frames: bool = True,
    max_tries: int = 3,
    retry_delay_sec: float = 1.0,
    name: str | None = None,
  ) -> bt.Node:
    """Builds the pipeline to capture RGB-D, estimate 6D poses, and dynamically update grasp frames.

    Args:
        approach_offset_z: Vertical offset in meters from grasp to pre-grasp.
        parent_object: World object owning the output frames.
        pregrasp_frame_name: Pre-grasp frame to publish.
        grasp_frame_name: Grasp frame to publish.
        tool_object_name: World object owning the moving tool frame.
        tool_frame_name: Moving tool frame, used to pick the grasp rotation
          closest to the arm's current wrist pose.
        publish_grasp_frames: Whether the cuboid-center heuristic publishes the
          grasp and pre-grasp frames. Set to False when an external grasp
          planner owns them; the workpiece pose update and the `min_safe_z`
          check still run, since both are localization concerns.
        max_tries: Attempts before the pipeline gives up.
        retry_delay_sec: Dwell between attempts.
        name: Optional custom behavior tree task name.

    Returns:
        Behavior tree node running the perception pipeline.
    """
    task_name = name or "Perception & Dynamic Grasp Frame Update Pipeline"

    skills = self._solution.skills

    # 1. Capture RGB-D Images
    capture_action = skills.ai.intrinsic.capture_images(
      camera=self._camera_resource,
      sensor_ids=self._sensor_ids,
      log_debug_data=self._log_debug_data,
    )
    capture_task = bt.Task(
      action=capture_action, name="1. Capture RGB-D Images"
    )

    # 2. Estimate 6D Poses via Multi-View / FoundationPose
    pkg = (
      id_utils.package_from(self._pose_estimator_id)
      if id_utils.is_id(self._pose_estimator_id)
      else "ai.intrinsic"
    )
    est_name = (
      id_utils.name_from(self._pose_estimator_id)
      if id_utils.is_id(self._pose_estimator_id)
      else self._pose_estimator_id
    )

    pose_estimator_proto = pose_estimator_id_pb2.PoseEstimatorId(
      id=est_name,
      package=pkg,
    )

    estimate_action = skills.ai.intrinsic.estimate_pose_multi_view(
      perception=self._perception_resource,
      pose_estimator=pose_estimator_proto,
      capture_data=[capture_action.result.capture_data],
      min_num_instances=self._min_num_instances,
      log_debug_data=self._log_debug_data,
    )
    estimate_task = bt.Task(
      action=estimate_action, name="2. Estimate 6D Workpiece Poses"
    )

    # 3. Workpiece pose update, and optionally the cuboid-center grasp and
    #    pre-grasp frames, via bt.PythonScript
    calc_task = self._create_frame_calc_script_task(
      estimate_action=estimate_action,
      approach_offset_z=approach_offset_z,
      parent_object=parent_object,
      pregrasp_frame_name=pregrasp_frame_name,
      grasp_frame_name=grasp_frame_name,
      tool_object_name=tool_object_name,
      tool_frame_name=tool_frame_name,
      publish_grasp_frames=publish_grasp_frames,
    )

    acquisition_and_calc_seq = bt.Sequence(
      name="Perception Capture, Estimation & Frame Calculation",
      children=[
        capture_task,
        estimate_task,
        calc_task,
      ],
    )
    if max_tries > 1:
      recovery_task = create_dwell_task(
        dwell_time_sec=retry_delay_sec,
        solution=self._solution,
        task_name=f"Perception Retry Dwell ({retry_delay_sec}s)",
      )
      return bt.Retry(
        max_tries=max_tries,
        child=acquisition_and_calc_seq,
        recovery=recovery_task,
        name=task_name,
      )
    return acquisition_and_calc_seq

  def _create_frame_calc_script_task(
    self,
    estimate_action: bt.ActionBase,
    approach_offset_z: float,
    parent_object: str,
    pregrasp_frame_name: str,
    grasp_frame_name: str,
    tool_object_name: str,
    tool_frame_name: str,
    publish_grasp_frames: bool = True,
  ) -> bt.Task:
    """Builds the bt.PythonScript task for dynamic frame calculation and world updates."""
    first_est = estimate_action.result.estimates[0].root_t_target
    return self._frame_calc_task(
      position=(first_est.position.x, first_est.position.y, first_est.position.z),
      orientation=(
        first_est.orientation.x,
        first_est.orientation.y,
        first_est.orientation.z,
        first_est.orientation.w,
      ),
      camera_name=self._camera_name,
      target_scene_object_id=self._scene_object_id,
      approach_offset_z=approach_offset_z,
      parent_object=parent_object,
      pregrasp_frame_name=pregrasp_frame_name,
      grasp_frame_name=grasp_frame_name,
      tool_object_name=tool_object_name,
      tool_frame_name=tool_frame_name,
      publish_grasp_frames=publish_grasp_frames,
      task_name=(
        "3. Calculate & Update Dynamic Grasp & Pre-Grasp Frames"
        if publish_grasp_frames
        else "3. Update Detected Workpiece Pose"
      ),
    )

  def build_frame_update_task_from_world(
    self,
    workpiece_object_name: str,
    approach_offset_z: float,
    parent_object: str,
    pregrasp_frame_name: str,
    grasp_frame_name: str,
    tool_object_name: str,
    tool_frame_name: str,
  ) -> bt.Task:
    """Grasp frames from the workpiece's pose in the belief world (blind grid pick).

    The pose is read when the tree is built; the same frame calculation as
    the perception path then runs in the executive with that pose.
    """
    world = self._solution.world
    root_t_part = world.get_transform(
      world.root, world.get_object(workpiece_object_name)
    )
    q = root_t_part.quaternion
    return self._frame_calc_task(
      position=tuple(float(v) for v in root_t_part.translation),
      orientation=(float(q.x), float(q.y), float(q.z), float(q.w)),
      camera_name="",
      target_scene_object_id="",
      approach_offset_z=approach_offset_z,
      parent_object=parent_object,
      pregrasp_frame_name=pregrasp_frame_name,
      grasp_frame_name=grasp_frame_name,
      tool_object_name=tool_object_name,
      tool_frame_name=tool_frame_name,
      publish_grasp_frames=True,
      task_name="Calculate Grasp & Pre-Grasp Frames from Known Part Pose",
    )

  def _frame_calc_task(
    self,
    position,
    orientation,
    camera_name: str,
    target_scene_object_id: str,
    approach_offset_z: float,
    parent_object: str,
    pregrasp_frame_name: str,
    grasp_frame_name: str,
    tool_object_name: str,
    tool_frame_name: str,
    publish_grasp_frames: bool,
    task_name: str,
  ) -> bt.Task:
    """The frame calculation PythonScript; pose components may be blackboard values."""
    if hasattr(self._solution, "proto_builder") and not isinstance(
      self._solution.proto_builder, mock.MagicMock
    ):
      signature = self._solution.proto_builder.create_signature_with_args(
        parameters=pb.MessageSpec(
          fields=[
            pb.FieldSpec(
              type="float",
              name="pos_x",
              number=1,
              arg=position[0],
            ),
            pb.FieldSpec(
              type="float",
              name="pos_y",
              number=2,
              arg=position[1],
            ),
            pb.FieldSpec(
              type="float",
              name="pos_z",
              number=3,
              arg=position[2],
            ),
            pb.FieldSpec(
              type="float",
              name="ori_x",
              number=4,
              arg=orientation[0],
            ),
            pb.FieldSpec(
              type="float",
              name="ori_y",
              number=5,
              arg=orientation[1],
            ),
            pb.FieldSpec(
              type="float",
              name="ori_z",
              number=6,
              arg=orientation[2],
            ),
            pb.FieldSpec(
              type="float",
              name="ori_w",
              number=7,
              arg=orientation[3],
            ),
            pb.FieldSpec(
              type="float",
              name="approach_offset_z",
              number=8,
              arg=approach_offset_z,
            ),
            pb.FieldSpec(
              type="string",
              name="parent_object",
              number=9,
              arg=parent_object,
            ),
            pb.FieldSpec(
              type="string",
              name="pregrasp_frame_name",
              number=10,
              arg=pregrasp_frame_name,
            ),
            pb.FieldSpec(
              type="string",
              name="grasp_frame_name",
              number=11,
              arg=grasp_frame_name,
            ),
            pb.FieldSpec(
              type="string",
              name="camera_name",
              number=12,
              arg=camera_name,
            ),
            pb.FieldSpec(
              type="string",
              name="target_scene_object_id",
              number=13,
              arg=target_scene_object_id,
            ),
            pb.FieldSpec(
              type="float",
              name="min_safe_z",
              number=14,
              arg=self._min_safe_z,
            ),
            pb.FieldSpec(
              type="string",
              name="tool_object_name",
              number=15,
              arg=tool_object_name,
            ),
            pb.FieldSpec(
              type="string",
              name="tool_frame_name",
              number=16,
              arg=tool_frame_name,
            ),
            pb.FieldSpec(
              type="bool",
              name="publish_grasp_frames",
              number=17,
              arg=publish_grasp_frames,
            ),
            pb.FieldSpec(
              type="bool",
              name="pose_in_root_frame",
              number=18,
              arg=self._pose_in_root_frame,
            ),
          ]
        ),
      )
    else:
      signature = None

    calc_script = bt.PythonScript(
      signature_with_args=signature,
      function_body=load_python_script(calculate_and_update_dynamic_frames),
    )
    return bt.Task(action=calc_script, name=task_name)
