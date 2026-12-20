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

"""Unit tests for dynamic_frame_calculator and math_utils geometric logic."""

import math
from typing import Any
from unittest import mock

from absl.testing import absltest
from intrinsic.math.python import data_types

from src.utils.dynamic_frame_calculator import (
  calculate_and_update_dynamic_frames,
)
from src.utils.math_utils import (
  create_transform_node_ref,
  describe_motion_types,
  normalize_angle,
  normalize_joint_angles,
  normalize_motion_types,
  object_exists_in_world,
  resolve_pinch_gripper_resource,
  resource_supports_service_state,
)
from src.utils.random_placement import (
  randomize_placement_frame,
  save_unshifted_placement_frames,
  update_mesh_return_frames,
)
from src.utils.script_utils import load_python_script


def _make_params(**overrides: Any) -> Any:
  """Creates a parameter object mimicking SBL PythonScript params proto."""
  defaults = {
    "parent_object": "root",
    "camera_name": "orbbec_camera",
    "pos_x": 0.30,
    "pos_y": -0.20,
    "pos_z": 1.05,
    "ori_x": 0.0,
    "ori_y": 0.0,
    "ori_z": 0.0,
    "ori_w": 1.0,
    "approach_offset_z": 0.08,
    "pregrasp_frame_name": "pre_grasp",
    "grasp_frame_name": "grasp",
    "target_scene_object_id": "ai.intrinsic.raw_stock_2x3x5",
    "min_safe_z": 0.95,
    "tool_object_name": "gripper",
    "tool_frame_name": "tool_frame",
    "pose_in_root_frame": False,
  }
  defaults.update(overrides)
  params = mock.MagicMock()
  for key, val in defaults.items():
    setattr(params, key, val)
  return params


class DynamicFrameCalculatorTest(absltest.TestCase):
  """Tests 3D pose composition, grasp axis alignment, and SO(3) selection."""

  def test_exec_via_load_python_script_in_isolated_namespace(self) -> None:
    """Verifies the script executes hermetically via exec() like bt.PythonScript."""
    script_code = load_python_script(calculate_and_update_dynamic_frames)
    mock_world = mock.MagicMock()
    mock_root = mock.MagicMock()
    mock_root.list_frames.return_value = []
    mock_world.root = mock_root
    mock_world.get_transform.return_value = None

    context = mock.MagicMock()
    context.object_world = mock_world
    params = _make_params(pos_z=1.02, min_safe_z=0.95)

    isolated_globals = {"context": context, "params": params}
    exec(script_code, isolated_globals)  # noqa: S102

    self.assertEqual(mock_world.create_frame.call_count, 2)
    created_names = {
      call.kwargs["frame_name"]
      for call in mock_world.create_frame.call_args_list
    }
    self.assertEqual(created_names, {"pre_grasp", "grasp"})

  def test_camera_to_root_transform_composition_and_approach_offset(
    self,
  ) -> None:
    """Verifies root_t_target = root_t_camera * cam_pose and Z approach offset."""
    mock_world = mock.MagicMock()
    mock_root = mock.MagicMock()
    mock_root.list_frames.return_value = []
    mock_world.root = mock_root
    mock_camera = mock.MagicMock()
    mock_world.orbbec_camera = mock_camera

    # Camera mounted at (0.1, 0.2, 1.5) in root with identity rotation
    root_t_camera = data_types.Pose3(
      data_types.Rotation3(data_types.Quaternion([0.0, 0.0, 0.0, 1.0])),
      [0.1, 0.2, 1.5],
    )

    def _get_transform(node_a: Any, node_b: Any) -> data_types.Pose3 | None:
      del node_a
      if node_b is mock_camera.sensor:
        return root_t_camera
      return None

    mock_world.get_transform.side_effect = _get_transform

    context = mock.MagicMock()
    context.object_world = mock_world
    # Part at (0.05, -0.05, -0.45) in camera frame -> (0.15, 0.15, 1.05) in root
    params = _make_params(
      pos_x=0.05,
      pos_y=-0.05,
      pos_z=-0.45,
      approach_offset_z=0.08,
      min_safe_z=0.95,
    )

    calculate_and_update_dynamic_frames(context, params)

    created_poses = {
      call.kwargs["frame_name"]: call.kwargs["parent_t_frame"]
      for call in mock_world.create_frame.call_args_list
    }
    grasp_pose = created_poses["grasp"]
    pregrasp_pose = created_poses["pre_grasp"]

    self.assertAlmostEqual(float(grasp_pose.translation[0]), 0.15, places=5)
    self.assertAlmostEqual(float(grasp_pose.translation[1]), 0.15, places=5)
    self.assertAlmostEqual(float(grasp_pose.translation[2]), 1.05, places=5)

    self.assertAlmostEqual(float(pregrasp_pose.translation[0]), 0.15, places=5)
    self.assertAlmostEqual(float(pregrasp_pose.translation[1]), 0.15, places=5)
    self.assertAlmostEqual(
      float(pregrasp_pose.translation[2]), 1.05 + 0.08, places=5
    )

  def test_pose_in_root_frame_skips_camera_transform(self) -> None:
    """Verifies pose_in_root_frame=True uses detected_pose directly in root."""
    mock_world = mock.MagicMock()
    mock_root = mock.MagicMock()
    mock_root.list_frames.return_value = []
    mock_world.root = mock_root
    # Camera is absent from world to prove camera transform lookup is skipped.
    mock_world.orbbec_camera = None
    mock_world.get_transform.return_value = None

    context = mock.MagicMock()
    context.object_world = mock_world
    params = _make_params(
      pos_x=0.35,
      pos_y=-0.15,
      pos_z=1.05,
      approach_offset_z=0.08,
      min_safe_z=0.95,
      pose_in_root_frame=True,
    )

    calculate_and_update_dynamic_frames(context, params)

    created_poses = {
      call.kwargs["frame_name"]: call.kwargs["parent_t_frame"]
      for call in mock_world.create_frame.call_args_list
    }
    grasp_pose = created_poses["grasp"]
    pregrasp_pose = created_poses["pre_grasp"]

    self.assertAlmostEqual(float(grasp_pose.translation[0]), 0.35, places=5)
    self.assertAlmostEqual(float(grasp_pose.translation[1]), -0.15, places=5)
    self.assertAlmostEqual(float(grasp_pose.translation[2]), 1.05, places=5)
    self.assertAlmostEqual(
      float(pregrasp_pose.translation[2]), 1.05 + 0.08, places=5
    )

  def test_updates_existing_frames_and_target_scene_object(self) -> None:
    """Verifies update_transform is used when frames and target object exist."""
    mock_world = mock.MagicMock()
    mock_root = mock.MagicMock()
    mock_root.list_frames.return_value = ["pre_grasp", "grasp"]
    mock_world.root = mock_root
    mock_world.get_transform.return_value = None

    mock_stock = mock.MagicMock()
    mock_stock.parent = mock_root
    setattr(mock_world, "ai.intrinsic.raw_stock_2x3x5", None)
    mock_world.raw_stock_2x3x5 = mock_stock

    context = mock.MagicMock()
    context.object_world = mock_world
    params = _make_params(
      target_scene_object_id="ai.intrinsic.raw_stock_2x3x5",
      pos_z=1.00,
    )

    calculate_and_update_dynamic_frames(context, params)

    mock_world.create_frame.assert_not_called()
    # 1 update for raw_stock_2x3x5 + 2 updates for pre_grasp and grasp
    self.assertEqual(mock_world.update_transform.call_count, 3)

  def test_upright_workpiece_falls_back_to_medium_axis_az(self) -> None:
    """When local X points along root Z (|ax[2]| >= 0.7), alignment uses local Z."""
    mock_world = mock.MagicMock()
    mock_root = mock.MagicMock()
    mock_root.list_frames.return_value = []
    mock_world.root = mock_root
    mock_world.get_transform.return_value = None

    # Pitch -90 deg around Y so local X [1, 0, 0] -> [0, 0, 1] (vertical)
    # and local Z [0, 0, 1] -> [-1, 0, 0] (along -X in root XY plane, theta = pi)
    half_angle = -math.pi / 4.0
    params = _make_params(
      ori_x=0.0,
      ori_y=math.sin(half_angle),
      ori_z=0.0,
      ori_w=math.cos(half_angle),
      pos_z=1.00,
    )

    context = mock.MagicMock()
    context.object_world = mock_world
    calculate_and_update_dynamic_frames(context, params)

    grasp_pose = next(
      call.kwargs["parent_t_frame"]
      for call in mock_world.create_frame.call_args_list
      if call.kwargs["frame_name"] == "grasp"
    )
    # With psi = pi, half_psi = pi/2, c1 = (0, 1, 0, 0)
    q = grasp_pose.rotation.quaternion
    self.assertAlmostEqual(abs(float(q.y)), 1.0, places=5)
    self.assertAlmostEqual(float(q.x), 0.0, places=5)

  def test_geodesic_so3_selection_picks_closest_quaternion_to_current_tool(
    self,
  ) -> None:
    """Verifies candidate quaternion maximizing dot(c, cur_q) is chosen."""
    mock_world = mock.MagicMock()
    mock_root = mock.MagicMock()
    mock_root.list_frames.return_value = []
    mock_world.root = mock_root

    # With identity target rotation, psi = 0 -> half_psi = 0.
    # Candidates are:
    #   c1  = (1, 0, 0, 0)
    #  -c1  = (-1, 0, 0, 0)
    #   c2  = (0, 1, 0, 0)
    #  -c2  = (0, -1, 0, 0)
    # Set current tool orientation close to -c2 = (0, -1, 0, 0).
    tool_pose = data_types.Pose3(
      data_types.Rotation3(data_types.Quaternion([0.0, -1.0, 0.0, 0.0])),
      [0.3, -0.2, 1.1],
    )

    def _get_transform(node_a: Any, node_b: Any) -> data_types.Pose3 | None:
      del node_a
      if node_b is mock_world.gripper.tool_frame:
        return tool_pose
      return None

    mock_world.get_transform.side_effect = _get_transform

    context = mock.MagicMock()
    context.object_world = mock_world
    params = _make_params(pos_z=1.00)

    calculate_and_update_dynamic_frames(context, params)

    grasp_pose = next(
      call.kwargs["parent_t_frame"]
      for call in mock_world.create_frame.call_args_list
      if call.kwargs["frame_name"] == "grasp"
    )
    q = grasp_pose.rotation.quaternion
    # Must match -c2 = (0, -1, 0, 0)
    self.assertAlmostEqual(float(q.x), 0.0, places=5)
    self.assertAlmostEqual(float(q.y), -1.0, places=5)
    self.assertAlmostEqual(float(q.z), 0.0, places=5)
    self.assertAlmostEqual(float(q.w), 0.0, places=5)

  def test_randomize_placement_frame_shifts_pregrasp_and_grasp_in_lockstep(
    self,
  ) -> None:
    """Verifies pre_grasp and grasp receive identical XY/RZ shifts."""
    mock_world = mock.MagicMock()
    mock_root = mock.MagicMock()
    mock_world.root = mock_root

    pregrasp_initial = data_types.Pose3(
      data_types.Rotation3(data_types.Quaternion([1.0, 0.0, 0.0, 0.0])),
      [0.30, -0.20, 1.13],
    )
    grasp_initial = data_types.Pose3(
      data_types.Rotation3(data_types.Quaternion([1.0, 0.0, 0.0, 0.0])),
      [0.30, -0.20, 1.05],
    )

    def _get_transform(node_a: Any, node_b: Any) -> data_types.Pose3:
      del node_a
      if node_b is mock_root.pre_grasp_unshifted:
        return pregrasp_initial
      if node_b is mock_root.grasp_unshifted:
        return grasp_initial
      raise AssertionError(f"Unexpected node_b: {node_b}")

    mock_world.get_transform.side_effect = _get_transform
    context = mock.MagicMock()
    context.object_world = mock_world

    params = _make_params(
      parent_object="root",
      frame_name="pre_grasp",
      return_center_x=0.4,
      return_center_y=0.0,
      return_bounds_x=0.02,
      return_bounds_y=0.04,
      return_bounds_rz_degrees=20.0,
      grasp_frame_name="grasp",
    )
    randomize_placement_frame(context, params)

    self.assertEqual(mock_world.update_transform.call_count, 2)
    updated_poses = {
      call.kwargs["node_b"]: call.kwargs["a_t_b"]
      for call in mock_world.update_transform.call_args_list
    }
    pregrasp_updated = updated_poses[mock_root.pre_grasp]
    grasp_updated = updated_poses[mock_root.grasp]

    self.assertAlmostEqual(
      float(pregrasp_updated.translation[0]),
      float(grasp_updated.translation[0]),
      places=6,
    )
    self.assertAlmostEqual(
      float(pregrasp_updated.translation[1]),
      float(grasp_updated.translation[1]),
      places=6,
    )
    self.assertGreaterEqual(float(pregrasp_updated.translation[0]), 0.39)
    self.assertLessEqual(float(pregrasp_updated.translation[0]), 0.41)
    self.assertGreaterEqual(float(pregrasp_updated.translation[1]), -0.02)
    self.assertLessEqual(float(pregrasp_updated.translation[1]), 0.02)
    self.assertAlmostEqual(
      float(pregrasp_updated.translation[2]), 1.13, places=6
    )
    self.assertAlmostEqual(float(grasp_updated.translation[2]), 1.05, places=6)

    q_pre = pregrasp_updated.rotation.quaternion
    q_grasp = grasp_updated.rotation.quaternion
    self.assertAlmostEqual(float(q_pre.x), float(q_grasp.x), places=6)
    self.assertAlmostEqual(float(q_pre.y), float(q_grasp.y), places=6)
    self.assertAlmostEqual(float(q_pre.z), float(q_grasp.z), places=6)
    self.assertAlmostEqual(float(q_pre.w), float(q_grasp.w), places=6)

  def test_publish_grasp_frames_false_still_updates_workpiece_pose(
    self,
  ) -> None:
    """With an external planner, only the localization half must run."""
    mock_world = mock.MagicMock()
    mock_root = mock.MagicMock()
    mock_root.list_frames.return_value = []
    mock_world.root = mock_root
    mock_world.get_transform.return_value = None

    mock_stock = mock.MagicMock()
    mock_stock.parent = mock_root
    # A bare MagicMock would auto-create the dotted id and satisfy the first
    # lookup, so null it out to exercise the short-name fallback as the real
    # world does.
    setattr(mock_world, "ai.intrinsic.raw_stock_2x3x5", None)
    mock_world.raw_stock_2x3x5 = mock_stock

    context = mock.MagicMock()
    context.object_world = mock_world
    params = _make_params(pos_z=1.00, publish_grasp_frames=False)

    calculate_and_update_dynamic_frames(context, params)

    mock_world.create_frame.assert_not_called()
    mock_world.update_transform.assert_called_once()
    self.assertIs(
      mock_world.update_transform.call_args.kwargs["node_b"], mock_stock
    )

  def test_publish_grasp_frames_false_still_enforces_min_safe_z(self) -> None:
    mock_world = mock.MagicMock()
    mock_root = mock.MagicMock()
    mock_root.list_frames.return_value = []
    mock_world.root = mock_root
    mock_world.get_transform.return_value = None

    context = mock.MagicMock()
    context.object_world = mock_world
    params = _make_params(
      pos_z=0.50, min_safe_z=0.95, publish_grasp_frames=False
    )

    with self.assertRaisesRegex(ValueError, "below "):
      calculate_and_update_dynamic_frames(context, params)

  def test_omitted_publish_grasp_frames_defaults_to_publishing(self) -> None:
    """Signatures generated before the flag existed must keep working."""
    mock_world = mock.MagicMock()
    mock_root = mock.MagicMock()
    mock_root.list_frames.return_value = []
    mock_world.root = mock_root
    mock_world.get_transform.return_value = None

    context = mock.MagicMock()
    context.object_world = mock_world

    class _LegacyParams:
      """Params object without the publish_grasp_frames field."""

      parent_object = "root"
      camera_name = "orbbec_camera"
      pos_x = 0.30
      pos_y = -0.20
      pos_z = 1.05
      ori_x = 0.0
      ori_y = 0.0
      ori_z = 0.0
      ori_w = 1.0
      approach_offset_z = 0.08
      pregrasp_frame_name = "pre_grasp"
      grasp_frame_name = "grasp"
      target_scene_object_id = ""
      min_safe_z = 0.95
      tool_object_name = "gripper"
      tool_frame_name = "tool_frame"

    mock_world.orbbec_camera = mock.MagicMock()
    calculate_and_update_dynamic_frames(context, _LegacyParams())

    self.assertEqual(mock_world.create_frame.call_count, 2)


class _FrameWorld:
  """Stores frame poses on a single parent so scripts read what they wrote."""

  def __init__(self, poses: dict[str, data_types.Pose3]) -> None:
    self.poses = dict(poses)
    self.root = mock.MagicMock()
    self.root.frame_names = list(poses)
    self.created: list[str] = []

  def _name(self, node: Any) -> str:
    return next(
      n for n in self.root.frame_names if getattr(self.root, n) is node
    )

  def get_transform(self, node_a: Any, node_b: Any) -> data_types.Pose3:
    del node_a
    return self.poses[self._name(node_b)]

  def update_transform(self, node_a: Any, node_b: Any, a_t_b: Any) -> None:
    del node_a
    self.poses[self._name(node_b)] = a_t_b

  def create_frame(self, frame_name: str, parent: Any, parent_t_frame: Any):
    del parent
    self.created.append(frame_name)
    self.root.frame_names.append(frame_name)
    self.poses[frame_name] = parent_t_frame


class ReturnPlacementRetryTest(absltest.TestCase):
  def test_repeated_samples_stay_around_the_saved_frames(self) -> None:
    """Retries resample around the saved pose instead of adding up shifts."""
    base_rotation = data_types.Rotation3(
      data_types.Quaternion([1.0, 0.0, 0.0, 0.0])
    )
    world = _FrameWorld(
      {
        "pre_grasp": data_types.Pose3(base_rotation, [0.3, -0.2, 1.13]),
        "grasp": data_types.Pose3(base_rotation, [0.3, -0.2, 1.05]),
      }
    )
    context = mock.Mock(object_world=world)
    params = _make_params(
      parent_object="root",
      frame_name="pre_grasp",
      return_center_x=0.4,
      return_center_y=0.0,
      return_bounds_x=0.02,
      return_bounds_y=0.04,
      return_bounds_rz_degrees=20.0,
      grasp_frame_name="grasp",
    )

    for _ in range(2):  # A second return updates the saved frames in place.
      save_unshifted_placement_frames(context, params)
    self.assertEqual(world.created, ["pre_grasp_unshifted", "grasp_unshifted"])

    for _ in range(20):
      randomize_placement_frame(context, params)
      for name, z in (("pre_grasp", 1.13), ("grasp", 1.05)):
        pose = world.poses[name]
        offset = base_rotation.inverse() * pose.rotation
        angle = 2 * math.degrees(math.acos(min(1.0, abs(offset.quaternion.w))))
        self.assertLessEqual(angle, 10.0 + 1e-6)
        self.assertAlmostEqual(float(pose.translation[2]), z, places=6)
        self.assertLessEqual(abs(float(pose.translation[0]) - 0.4), 0.01 + 1e-9)
        self.assertLessEqual(abs(float(pose.translation[1])), 0.02 + 1e-9)


class MeshReturnFramesTest(absltest.TestCase):
  def test_places_the_part_at_the_target_despite_changed_grip_and_return_shift(
    self,
  ):
    params = _make_params(
      workpiece_object_name="bracket", pregrasp_distance_m=0.1
    )
    # Noncommuting rotations catch swapped transforms and wrong-frame offsets.
    desired = data_types.Pose3.from_vec7(
      [0.25, -0.15, 0.72, 0, 0, math.sin(0.3), math.cos(0.3)]
    )
    part_t_tool = data_types.Pose3.from_vec7(
      [0.02, -0.01, 0.04, math.sin(0.5), 0, 0, math.cos(0.5)]
    )
    for existing in (False, True):
      with self.subTest(existing=existing):
        world = mock.MagicMock()
        world.root.frame_names = (
          ["grasp_return", "pre_grasp_return"] if existing else []
        )
        world.get_transform.side_effect = [desired, part_t_tool]
        exec(  # noqa: S102
          load_python_script(update_mesh_return_frames),
          {"context": mock.Mock(object_world=world), "params": params},
        )
        calls = (
          world.update_transform.call_args_list
          if existing
          else world.create_frame.call_args_list
        )
        self.assertLen(calls, 2)
        poses = [
          call.kwargs["a_t_b" if existing else "parent_t_frame"]
          for call in calls
        ]
        self.assertTrue(
          (poses[0] * part_t_tool.inverse()).almost_equal(desired)
        )
        self.assertTrue(
          (poses[0].inverse() * poses[1]).almost_equal(
            data_types.Pose3(translation=[0, 0, -0.1])
          )
        )
        self.assertEqual(
          world.get_transform.call_args_list,
          [
            mock.call(world.root, world.get_frame.return_value),
            mock.call(
              world.get_object.return_value, world.get_frame.return_value
            ),
          ],
        )


class MathUtilsTest(absltest.TestCase):
  """Unit tests for math_utils helper functions."""

  def test_normalize_angle_and_joint_angles(self) -> None:
    self.assertAlmostEqual(normalize_angle(0.0), 0.0)
    self.assertAlmostEqual(normalize_angle(1.5 * math.pi), -0.5 * math.pi)
    self.assertAlmostEqual(normalize_angle(-1.5 * math.pi), 0.5 * math.pi)

    wrapped = normalize_joint_angles([0.0, 2.5 * math.pi, -2.5 * math.pi])
    self.assertAlmostEqual(wrapped[0], 0.0)
    self.assertAlmostEqual(wrapped[1], 0.5 * math.pi)
    self.assertAlmostEqual(wrapped[2], -0.5 * math.pi)

  def test_normalize_and_describe_motion_types(self) -> None:
    self.assertEqual(normalize_motion_types("LINEAR", 3), ["LINEAR"] * 3)
    self.assertEqual(
      normalize_motion_types(["ANY", "LINEAR"], 2), ["ANY", "LINEAR"]
    )
    with self.assertRaisesRegex(ValueError, "motion_type has 2 entries"):
      normalize_motion_types(["ANY", "LINEAR"], 3)

    self.assertEqual(describe_motion_types(["ANY", "ANY"]), "ANY")
    self.assertEqual(describe_motion_types(["ANY", "LINEAR"]), "ANY/LINEAR")

  def test_object_exists_in_world(self) -> None:
    self.assertFalse(object_exists_in_world(None, "root"))
    self.assertFalse(object_exists_in_world(mock.MagicMock(), None))
    self.assertFalse(object_exists_in_world(mock.MagicMock(), ""))

    mock_solution = mock.MagicMock()
    mock_solution.world.list_object_names.return_value = ["root", "ur_module"]
    self.assertTrue(object_exists_in_world(mock_solution, "ur_module"))
    self.assertFalse(object_exists_in_world(mock_solution, "cnc_enclosure"))

  def test_create_transform_node_ref(self) -> None:
    obj_ref = create_transform_node_ref("ur_module")
    self.assertEqual(obj_ref.by_name.object.object_name, "ur_module")
    self.assertFalse(obj_ref.by_name.HasField("frame"))

    frame_ref = create_transform_node_ref("gripper", "tool_frame")
    self.assertEqual(frame_ref.by_name.frame.object_name, "gripper")
    self.assertEqual(frame_ref.by_name.frame.frame_name, "tool_frame")

  def test_resolve_pinch_gripper_resource(self) -> None:
    class _StrictResources:
      def __init__(self, items: dict[str, object]) -> None:
        self._items = items

      def __getitem__(self, name: str) -> object:
        return self._items[name]

      def __getattr__(self, name: str) -> object:
        return self._items[name]

    bare = mock.Mock(types=["intrinsic_proto.eoat.PinchGripper"])
    prefixed = mock.Mock(types=("grpc://intrinsic_proto.eoat.PinchGripper",))
    bad_types = mock.Mock(types="intrinsic_proto.eoat.PinchGripper")
    incompatible = mock.Mock(types=["Icon2AdioPart"])
    solution = mock.Mock(
      resources=_StrictResources(
        {
          "vise_bare": bare,
          "vise_grpc": prefixed,
          "bad_types": bad_types,
          "adio": incompatible,
        }
      )
    )

    self.assertIsNone(resolve_pinch_gripper_resource(solution, None))
    self.assertIsNone(resolve_pinch_gripper_resource(solution, ""))
    self.assertIs(resolve_pinch_gripper_resource(solution, "vise_bare"), bare)
    self.assertIs(
      resolve_pinch_gripper_resource(solution, "vise_grpc"), prefixed
    )
    self.assertIsNone(resolve_pinch_gripper_resource(solution, "bad_types"))
    self.assertIsNone(resolve_pinch_gripper_resource(solution, "adio"))
    self.assertIsNone(resolve_pinch_gripper_resource(solution, "missing"))

  def test_resource_supports_service_state(self) -> None:
    bare = mock.Mock(types=["intrinsic_proto.services.v1.ServiceState"])
    prefixed = mock.Mock(
      types=("grpc://intrinsic_proto.services.v1.ServiceState",)
    )
    bad_types = mock.Mock(types="intrinsic_proto.services.v1.ServiceState")
    incompatible = mock.Mock(types=["intrinsic_proto.eoat.PinchGripper"])

    self.assertFalse(resource_supports_service_state(None))
    self.assertTrue(resource_supports_service_state(bare))
    self.assertTrue(resource_supports_service_state(prefixed))
    self.assertFalse(resource_supports_service_state(bad_types))
    self.assertFalse(resource_supports_service_state(incompatible))


if __name__ == "__main__":
  absltest.main()
