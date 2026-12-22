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

"""Unit tests for `MoveItTwoStageMotionBackend`."""

from typing import Any
from unittest import mock

from absl.testing import absltest
from intrinsic.icon.proto import joint_space_pb2
from intrinsic.solutions import behavior_tree as bt
from intrinsic.world.proto import object_world_service_pb2
from intrinsic.world.python import object_world_resources

from src.core.config import RobotConfig
from src.core.types import JointPosition
from src.hardware.motion_backend import MotionBackendInterface
from src.hardware.robot import Robot
from third_party.intrinsic_moveit.moveit_motion_backend import (
  MoveItTwoStageMotionBackend,
)


def _make_fake_action(path_token: str) -> mock.MagicMock:
  """Creates a mock `bt.ActionBase` exposing `.result.path`."""
  action = mock.MagicMock(spec=bt.ActionBase)
  action.proto = mock.MagicMock()
  action.result = mock.MagicMock()
  action.result.path = path_token
  return action


def _make_mock_solution() -> tuple[
  mock.MagicMock, mock.MagicMock, mock.MagicMock
]:
  """Builds a mock solution with MoveIt plan and execute skills."""
  solution = mock.MagicMock()
  solution.world.list_object_names.return_value = [
    "root",
    "ur_module",
    "gripper",
    "raw_stock_2x3x5",
    "schunk_egp_64nnb",
  ]
  ur_proto = object_world_service_pb2.Object(
    id="ur_module_id",
    name="ur_module",
    name_is_global_alias=True,
    type=object_world_service_pb2.ObjectType.KINEMATIC_OBJECT,
    object_component=object_world_service_pb2.ObjectComponent(),
    kinematic_object_component=(
      object_world_service_pb2.KinematicObjectComponent()
    ),
  )
  ur_proto.kinematic_object_component.named_joint_configurations.add(
    name="home",
    joint_positions=[0.0, -1.57, 1.57, -1.57, -1.57, 0.0],
  )
  solution.world.ur_module = object_world_resources.KinematicObject(
    ur_proto, stub=None
  )

  plan_counter = 0

  def _plan_side_effect(**kwargs: Any) -> mock.MagicMock:
    nonlocal plan_counter
    del kwargs
    plan_counter += 1
    return _make_fake_action(f"plan_{plan_counter}.path")

  plan_skill = mock.MagicMock(side_effect=_plan_side_effect)
  motion_type_cls = plan_skill.ai.intrinsic.skills.moveit.MoveItPlanMotionParams
  motion_type_cls.MotionType.ANY = 0
  motion_type_cls.MotionType.LINEAR = 1
  motion_type_cls.MotionType.JOINT = 2

  execute_skill = mock.MagicMock(
    side_effect=lambda **kwargs: _make_fake_action("exec_result")
  )
  solution.skills.ai.intrinsic.moveit_plan_motion_skill = plan_skill
  solution.skills.ai.intrinsic.execute_geometric_trajectory = execute_skill
  solution.skills.ai.intrinsic.move_to_contact.return_value = bt.PythonScript(
    function_body="pass"
  )
  solution.skills.ai.intrinsic.attach_object_to_robot.return_value = (
    bt.PythonScript(function_body="pass")
  )
  solution.skills.ai.intrinsic.detach_object.return_value = bt.PythonScript(
    function_body="pass"
  )
  return solution, plan_skill, execute_skill


class MoveItTwoStageMotionBackendTest(absltest.TestCase):
  def setUp(self) -> None:
    super().setUp()
    self.robot_config = RobotConfig(
      arm_part_name="ur_module",
      tool_object_name="gripper",
      tool_frame_name="tool_frame",
    )
    self.solution, self.plan_skill, self.execute_skill = _make_mock_solution()
    self.backend = MoveItTwoStageMotionBackend(
      solution=self.solution,
      robot_config=self.robot_config,
    )

  def test_satisfies_motion_backend_interface(self) -> None:
    self.assertIsInstance(self.backend, MotionBackendInterface)

  def test_missing_plan_skill_raises_value_error(self) -> None:
    del self.solution.skills.ai.intrinsic.moveit_plan_motion_skill
    with self.assertRaisesRegex(
      ValueError, r"moveit_plan_motion_skill.*inctl asset install"
    ):
      MoveItTwoStageMotionBackend(
        solution=self.solution,
        robot_config=self.robot_config,
      )

  def test_missing_execute_skill_raises_value_error(self) -> None:
    del self.solution.skills.ai.intrinsic.execute_geometric_trajectory
    with self.assertRaisesRegex(
      ValueError, r"execute_geometric_trajectory.*//:omts_solution"
    ):
      MoveItTwoStageMotionBackend(
        solution=self.solution,
        robot_config=self.robot_config,
      )

  def test_init_validates_all_bounds(self) -> None:
    with self.assertRaisesRegex(ValueError, "group_name"):
      MoveItTwoStageMotionBackend(
        solution=self.solution,
        robot_config=self.robot_config,
        group_name="",
      )
    with self.assertRaisesRegex(ValueError, "group_name"):
      MoveItTwoStageMotionBackend(
        solution=self.solution,
        robot_config=self.robot_config,
        group_name="   ",
      )
    with self.assertRaisesRegex(ValueError, "tool_frame_name"):
      MoveItTwoStageMotionBackend(
        solution=self.solution,
        robot_config=self.robot_config,
        tool_frame_name="",
      )
    with self.assertRaisesRegex(ValueError, "tool_frame_name"):
      MoveItTwoStageMotionBackend(
        solution=self.solution,
        robot_config=self.robot_config,
        tool_frame_name="  ",
      )
    with self.assertRaisesRegex(ValueError, "timeout_ms"):
      MoveItTwoStageMotionBackend(
        solution=self.solution,
        robot_config=self.robot_config,
        timeout_ms=0.0,
      )
    with self.assertRaisesRegex(ValueError, "timeout_ms"):
      MoveItTwoStageMotionBackend(
        solution=self.solution,
        robot_config=self.robot_config,
        timeout_ms=-10.0,
      )
    with self.assertRaisesRegex(ValueError, "retry_attempts"):
      MoveItTwoStageMotionBackend(
        solution=self.solution,
        robot_config=self.robot_config,
        retry_attempts=0,
      )
    with self.assertRaisesRegex(ValueError, "blending_radius_rad"):
      MoveItTwoStageMotionBackend(
        solution=self.solution,
        robot_config=self.robot_config,
        blending_radius_rad=-0.01,
      )
    with self.assertRaisesRegex(ValueError, "settle_seconds"):
      MoveItTwoStageMotionBackend(
        solution=self.solution,
        robot_config=self.robot_config,
        settle_seconds=-0.1,
      )

  def test_rejects_disabled_collision_validation(self) -> None:
    with self.assertRaisesRegex(ValueError, "enable_collision_validation"):
      MoveItTwoStageMotionBackend(
        solution=self.solution,
        robot_config=self.robot_config,
        blending_radius_rad=0.05,
        enable_collision_validation=False,
      )
    with self.assertRaisesRegex(ValueError, "enable_collision_validation"):
      MoveItTwoStageMotionBackend(
        solution=self.solution,
        robot_config=self.robot_config,
        blending_radius_rad=0.0,
        enable_collision_validation=False,
      )

  def test_joint_move_wraps_plan_and_execute_in_retry(self) -> None:
    node = self.backend.build_move_joint_task("home")

    self.assertIsInstance(node, bt.Retry)
    self.assertEqual(node.max_tries, 2)
    self.assertEqual(node.name, "Move to home")
    self.assertIsInstance(node.child, bt.Sequence)
    self.assertLen(node.child.children, 2)
    self.assertEqual(node.child.children[0].name, "Plan: Move to home")
    self.assertEqual(node.child.children[1].name, "Execute: Move to home")

    plan_kwargs = self.plan_skill.call_args.kwargs
    self.assertEqual(plan_kwargs["motion_type"], 2)
    self.assertIsInstance(
      plan_kwargs["joint_position"], joint_space_pb2.JointVec
    )
    self.assertEqual(
      list(plan_kwargs["joint_position"].joints),
      [0.0, -1.57, 1.57, -1.57, -1.57, 0.0],
    )
    exec_kwargs = self.execute_skill.call_args.kwargs
    self.assertEqual(exec_kwargs["path"], "plan_1.path")
    self.assertEqual(exec_kwargs["blending_radius_rad"], 0.05)
    self.assertTrue(exec_kwargs["enable_collision_validation"])

  def test_joint_move_accepts_joint_position_and_sequence(self) -> None:
    self.backend.build_move_joint_task(
      JointPosition((0.1, 0.2, 0.3, 0.4, 0.5, 0.6))
    )
    jp_vec = self.plan_skill.call_args.kwargs["joint_position"]
    self.assertIsInstance(jp_vec, joint_space_pb2.JointVec)
    self.assertEqual(list(jp_vec.joints), [0.1, 0.2, 0.3, 0.4, 0.5, 0.6])

    self.backend.build_move_joint_task([0.6, 0.5, 0.4, 0.3, 0.2, 0.1])
    seq_vec = self.plan_skill.call_args.kwargs["joint_position"]
    self.assertIsInstance(seq_vec, joint_space_pb2.JointVec)
    self.assertEqual(list(seq_vec.joints), [0.6, 0.5, 0.4, 0.3, 0.2, 0.1])

  def test_retry_attempts_one_omits_retry_wrapper(self) -> None:
    backend = MoveItTwoStageMotionBackend(
      solution=self.solution,
      robot_config=self.robot_config,
      retry_attempts=1,
    )
    node = backend.build_move_joint_task("home")
    self.assertIsInstance(node, bt.Sequence)
    self.assertEqual(node.name, "Move to home")
    self.assertLen(node.children, 2)

  def test_settle_seconds_prepends_dwell_task(self) -> None:
    backend = MoveItTwoStageMotionBackend(
      solution=self.solution,
      robot_config=self.robot_config,
      settle_seconds=0.25,
    )
    node = backend.build_move_joint_task("home")
    self.assertIsInstance(node, bt.Retry)
    self.assertLen(node.child.children, 3)
    self.assertIn("Settle", node.child.children[0].name)

  def test_cartesian_move_forwards_offset_and_collision_settings(self) -> None:
    node = self.backend.build_move_cartesian_task(
      target_frame_name="vise_place",
      target_object_name="root",
      motion_type="LINEAR",
      target_frame_offset=((0.0, 0.0, -0.02), (0.0, 0.0, 0.0, 1.0)),
      excluded_collision_pairs=[("raw_stock_2x3x5", "schunk_egp_64nnb")],
    )

    self.assertIsInstance(node, bt.Retry)
    pose_cls = self.plan_skill.ai.intrinsic.skills.moveit.CartesianPoseTarget
    pose_kwargs = pose_cls.call_args.kwargs
    self.assertEqual(
      pose_kwargs["target_frame"].by_name.frame.frame_name, "vise_place"
    )
    self.assertAlmostEqual(pose_kwargs["target_frame_offset"].position.z, -0.02)
    plan_kwargs = self.plan_skill.call_args.kwargs
    exec_kwargs = self.execute_skill.call_args.kwargs
    self.assertEqual(plan_kwargs["motion_type"], 1)
    self.assertIn("collision_settings", plan_kwargs)
    self.assertIn("collision_settings", exec_kwargs)
    self.assertLen(exec_kwargs["collision_settings"].collision_rules, 1)

  def test_cartesian_move_rejects_tool_z_rotation_and_moving_offset(
    self,
  ) -> None:
    with self.assertRaises(NotImplementedError):
      self.backend.build_move_cartesian_task(
        target_frame_name="grasp",
        target_object_name="root",
        motion_type="ANY",
        allow_tool_z_rotation=True,
      )
    with self.assertRaises(NotImplementedError):
      self.backend.build_move_cartesian_task(
        target_frame_name="grasp",
        target_object_name="root",
        motion_type="ANY",
        moving_frame_offset=(0.0, 0.0, 0.01),
      )

  def test_blended_cartesian_splits_sequentially_with_final_offset(
    self,
  ) -> None:
    frames = [
      ("root", "transit"),
      ("root", "machine_approach"),
      ("root", "vise_pre_place"),
      ("root", "vise_place"),
    ]
    node = self.backend.build_move_blended_cartesian_task(
      target_frames=frames,
      motion_type=["ANY", "ANY", "ANY", "LINEAR"],
      target_frame_offset=((0.0, 0.0, -0.02), (0.0, 0.0, 0.0, 1.0)),
      excluded_collision_pairs=[("gripper", "raw_stock_2x3x5")],
      name="Load Vise Approach",
    )

    self.assertIsInstance(node, bt.Sequence)
    self.assertEqual(node.name, "Load Vise Approach")
    self.assertLen(node.children, 4)
    self.assertEqual(self.plan_skill.call_count, 4)
    self.assertEqual(self.execute_skill.call_count, 4)
    self.solution.world.list_object_names.assert_called_once()

    pose_cls = self.plan_skill.ai.intrinsic.skills.moveit.CartesianPoseTarget
    for idx in range(3):
      self.assertNotIn(
        "target_frame_offset", pose_cls.call_args_list[idx].kwargs
      )
      self.assertEqual(
        self.plan_skill.call_args_list[idx].kwargs["motion_type"], 0
      )
      self.assertIn(
        "collision_settings", self.execute_skill.call_args_list[idx].kwargs
      )
    final_pose_kwargs = pose_cls.call_args_list[3].kwargs
    self.assertAlmostEqual(
      final_pose_kwargs["target_frame_offset"].position.z, -0.02
    )
    self.assertEqual(self.plan_skill.call_args_list[3].kwargs["motion_type"], 1)

  def test_blended_cartesian_rejects_empty_targets(self) -> None:
    with self.assertRaisesRegex(
      ValueError, "target_frames must contain at least one target frame"
    ):
      self.backend.build_move_blended_cartesian_task(target_frames=[])

  def test_blended_cartesian_single_target_returns_direct_move(self) -> None:
    node = self.backend.build_move_blended_cartesian_task(
      target_frames=[("root", "vise_place")],
      motion_type="LINEAR",
      target_frame_offset=((0.0, 0.0, -0.02), (0.0, 0.0, 0.0, 1.0)),
      excluded_collision_pairs=[("gripper", "raw_stock_2x3x5")],
      name="Single Segment Move",
    )
    self.assertIsInstance(node, bt.Retry)
    self.assertEqual(node.name, "Single Segment Move")
    self.plan_skill.assert_called_once()
    self.execute_skill.assert_called_once()
    pose_cls = self.plan_skill.ai.intrinsic.skills.moveit.CartesianPoseTarget
    self.assertAlmostEqual(
      pose_cls.call_args.kwargs["target_frame_offset"].position.z, -0.02
    )
    self.solution.world.list_object_names.assert_called_once()

  def test_relative_cartesian_omits_reference_frame(self) -> None:
    node = self.backend.build_move_relative_cartesian_task(
      translation=(0.0, 0.0, -0.015),
      motion_type="LINEAR",
      excluded_collision_pairs=[("gripper", "raw_stock_2x3x5")],
    )

    self.assertIsInstance(node, bt.Retry)
    rel_cls = (
      self.plan_skill.ai.intrinsic.skills.moveit.RelativeCartesianPoseTarget
    )
    rel_kwargs = rel_cls.call_args.kwargs
    self.assertNotIn("reference_frame", rel_kwargs)
    self.assertAlmostEqual(rel_kwargs["relative_pose"].position.z, -0.015)
    self.assertAlmostEqual(rel_kwargs["relative_pose"].orientation.w, 1.0)
    self.assertIn("collision_settings", self.plan_skill.call_args.kwargs)
    self.assertIn("collision_settings", self.execute_skill.call_args.kwargs)

  def test_robot_delegates_moves_and_keeps_contact_and_attach(self) -> None:
    del self.solution.skills.ai.intrinsic.move_robot
    robot = Robot(
      solution=self.solution,
      config=self.robot_config,
      motion_backend=self.backend,
    )

    move_node = robot.build_move_cartesian_task(
      target_frame_name="view",
      target_object_name="root",
      motion_type="ANY",
    )
    self.assertIsInstance(move_node, bt.Retry)
    self.plan_skill.assert_called_once()
    self.execute_skill.assert_called_once()

    contact_task = robot.build_move_to_contact_task(
      direction=(0.0, 0.0, 1.0),
      contact_force_newtons=10.0,
      timeout_seconds=15.0,
    )
    self.assertIsInstance(contact_task, bt.Task)
    attach_task = robot.build_attach_object_task("raw_stock_2x3x5")
    self.assertIsInstance(attach_task, bt.Task)
    detach_task = robot.build_detach_object_task("raw_stock_2x3x5")
    self.assertIsInstance(detach_task, bt.Task)


if __name__ == "__main__":
  absltest.main()
