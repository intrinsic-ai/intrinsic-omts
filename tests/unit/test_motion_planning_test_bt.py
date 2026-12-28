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

"""TEST ONLY (DO NOT MERGE TO MAIN): Unit tests for motion_planning_test_bt."""

from unittest import mock

from absl import app
from absl.testing import absltest
from intrinsic.solutions import behavior_tree as bt
from intrinsic.solutions import execution

from src import motion_planning_test_app
from src.behaviors.motion_planning_test_bt import (
  build_motion_planning_test_behavior_tree,
)
from src.core.config import load_app_config
from src.core.types import MotionPlannerType, SimulationMode


def _make_fake_robot() -> mock.MagicMock:
  """Returns a mock Robot returning real `bt.Sequence` nodes for builders."""
  robot = mock.MagicMock()

  def _stub_task(*args, **kwargs) -> bt.Node:
    del args
    return bt.Sequence(name=kwargs.get("name", "move"), children=[])

  robot.build_move_cartesian_task.side_effect = _stub_task
  robot.build_move_blended_cartesian_task.side_effect = _stub_task
  robot.build_move_relative_cartesian_task.side_effect = _stub_task
  robot.build_move_joint_task.side_effect = _stub_task
  return robot


class MotionPlanningTestBtTest(absltest.TestCase):
  """Tests the perception-free MoveIt E2E test Behavior Tree and runner."""

  def test_omts_single_cycle_exercises_all_motion_modes(self) -> None:
    config = load_app_config("configs/omts/app_config.yaml")
    robot = _make_fake_robot()

    tree = build_motion_planning_test_behavior_tree(
      robot=robot,
      config=config,
      start_joint_positions=[0.1, -1.5, 1.2, -1.0, -1.5, 0.0],
      linear_offset_m=0.04,
      num_cycles=1,
    )

    self.assertIsInstance(tree.root, bt.Sequence)
    self.assertEqual(robot.build_move_cartesian_task.call_count, 2)
    robot.build_move_blended_cartesian_task.assert_called_once()
    blended_kwargs = robot.build_move_blended_cartesian_task.call_args.kwargs
    self.assertEqual(
      blended_kwargs["target_frames"],
      [("root", "transit"), ("root", "machine_approach")],
    )
    self.assertEqual(robot.build_move_relative_cartesian_task.call_count, 2)
    translations = [
      call.kwargs["translation"]
      for call in robot.build_move_relative_cartesian_task.call_args_list
    ]
    self.assertEqual(translations, [(0.0, 0.0, -0.04), (0.0, 0.0, 0.04)])
    robot.build_move_joint_task.assert_called_once()

  def test_lab_bb_01_skips_transit_and_optional_joint_return(self) -> None:
    config = load_app_config("configs/lab_bb_01/app_config.yaml")
    robot = _make_fake_robot()

    tree = build_motion_planning_test_behavior_tree(
      robot=robot,
      config=config,
      start_joint_positions=None,
    )

    self.assertIsInstance(tree.root, bt.Sequence)
    robot.build_move_blended_cartesian_task.assert_not_called()
    self.assertEqual(robot.build_move_cartesian_task.call_count, 3)
    robot.build_move_joint_task.assert_not_called()

  def test_cycle_loop_wrappers_and_invalid_offset(self) -> None:
    config = load_app_config("configs/omts/app_config.yaml")
    robot = _make_fake_robot()

    finite_tree = build_motion_planning_test_behavior_tree(
      robot=robot, config=config, num_cycles=3
    )
    self.assertIsInstance(finite_tree.root, bt.Loop)
    self.assertEqual(finite_tree.root.proto.loop.max_times, 3)

    continuous_tree = build_motion_planning_test_behavior_tree(
      robot=robot, config=config, num_cycles=0
    )
    self.assertIsInstance(continuous_tree.root, bt.Loop)
    self.assertEqual(continuous_tree.root.proto.loop.max_times, 0)

    for invalid_offset in (0.0, -0.02, float("nan")):
      with self.assertRaisesRegex(ValueError, "linear_offset_m"):
        build_motion_planning_test_behavior_tree(
          robot=robot, config=config, linear_offset_m=invalid_offset
        )

  def test_pipeline_runs_without_perception_resources(self) -> None:
    config = load_app_config("configs/omts/app_config.yaml")
    fake_solution = mock.MagicMock()
    fake_solution.world.ur_module.joint_positions = [0.0] * 6
    fake_backend = _make_fake_robot()

    with (
      mock.patch.object(
        motion_planning_test_app.deployments,
        "connect",
        return_value=fake_solution,
      ) as mock_connect,
      mock.patch.object(
        motion_planning_test_app,
        "create_motion_backend",
        return_value=fake_backend,
      ) as mock_factory,
    ):
      motion_planning_test_app.run_motion_planning_test_pipeline(
        solution_address="localhost:17080",
        config=config,
        motion_planner=MotionPlannerType.MOVEIT,
        simulation_mode=SimulationMode.PREVIEW,
        num_cycles=2,
      )

    mock_connect.assert_called_once_with(address="localhost:17080")
    mock_factory.assert_called_once_with(
      planner_type=MotionPlannerType.MOVEIT,
      solution=fake_solution,
      robot_config=config.robot,
      motion_config=config.motion,
    )
    fake_solution.executive.run.assert_called_once()
    run_kwargs = fake_solution.executive.run.call_args.kwargs
    self.assertEqual(
      run_kwargs["simulation_mode"],
      execution.Executive.SimulationMode.PREVIEW,
    )
    self.assertEqual(fake_solution.resources.mock_calls, [])
    fake_backend.build_move_joint_task.assert_called_once()

  def test_pipeline_skip_joint_return_and_main_usage_error(self) -> None:
    config = load_app_config("configs/omts/app_config.yaml")
    fake_solution = mock.MagicMock()
    fake_backend = _make_fake_robot()

    with (
      mock.patch.object(
        motion_planning_test_app.deployments,
        "connect",
        return_value=fake_solution,
      ),
      mock.patch.object(
        motion_planning_test_app,
        "create_motion_backend",
        return_value=fake_backend,
      ),
    ):
      motion_planning_test_app.run_motion_planning_test_pipeline(
        solution_address="localhost:17080",
        config=config,
        skip_joint_return=True,
      )

    fake_backend.build_move_joint_task.assert_not_called()
    with self.assertRaises(app.UsageError):
      motion_planning_test_app.main(["motion_planning_test_app", "extra"])


if __name__ == "__main__":
  absltest.main()
