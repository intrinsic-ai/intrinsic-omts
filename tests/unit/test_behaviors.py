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

"""Unit tests for Behavior Tree construction and structure."""

import dataclasses
import os
import re
from typing import Any
from unittest import mock

from absl.testing import absltest
from google.protobuf import descriptor_pb2
from intrinsic.assets.build_defs import asset_pb2
from intrinsic.assets.proto import id_pb2
from intrinsic.executive.proto import behavior_tree_pb2, proto_builder_pb2
from intrinsic.resources.proto import resource_handle_pb2
from intrinsic.skills.proto import equipment_pb2, skill_manifest_pb2
from intrinsic.solutions import behavior_tree as bt
from intrinsic.solutions import proto_building as pb
from intrinsic.solutions import provided
from intrinsic.solutions.internal import resources as sbl_resources
from intrinsic.solutions.internal import skill_generation, skill_utils
from intrinsic.world.proto import object_world_service_pb2
from intrinsic.world.python import object_world_resources

from src.behaviors.load_machine import build_load_machine_subtree
from src.behaviors.machine_tending_bt import build_machine_tending_behavior_tree
from src.behaviors.machining import build_machining_handshake_subtree
from src.behaviors.motions import (
  create_compliant_touchdown_task,
  create_seated_approach_tasks,
)
from src.behaviors.pick import build_pick_from_infeed_subtree
from src.behaviors.return_infeed import build_return_to_infeed_subtree
from src.behaviors.unload_machine import build_unload_machine_subtree
from src.core.config import load_app_config
from src.core.infeed import InfeedStrategy, PerceptionInfeedStrategy
from src.core.types import InfeedMode, MotionPlannerType
from src.hardware.grasping import GraspPlannerInterface
from src.hardware.gripper import DioGripper, GripperInterface, RobotiqGripper
from src.hardware.machine import CncMachineInterface, DioCncMachine
from src.hardware.motion_backend_factory import create_motion_backend
from src.hardware.robot import Robot
from src.hardware.vision import OrbbecVision, VisionInterface

_FAKE_PLANNER_TASK_NAME = "Fake Plan Grasp"


class _FakeGraspPlanner(GraspPlannerInterface):
  def __init__(self) -> None:
    self.calls: list[dict[str, str]] = []

  def build_plan_grasp_task(
    self,
    workpiece_object_name: str,
    parent_object: str = "root",
    grasp_frame_name: str = "grasp",
    pregrasp_frame_name: str = "pre_grasp",
    name: str | None = None,
  ) -> bt.Node:
    self.calls.append(
      {
        "workpiece_object_name": workpiece_object_name,
        "parent_object": parent_object,
        "grasp_frame_name": grasp_frame_name,
        "pregrasp_frame_name": pregrasp_frame_name,
      }
    )
    return bt.Sequence(name=name or _FAKE_PLANNER_TASK_NAME, children=[])


def _make_mock_node_builder(name_prefix: str):
  def _builder(*args, **kwargs):
    del args
    node_name = kwargs.get("name", name_prefix)
    return bt.Sequence(name=node_name, children=[])

  return _builder


class BehaviorsTest(absltest.TestCase):
  def setUp(self):
    super().setUp()
    self.config = load_app_config("configs/omts/app_config.yaml")

    self.robot = mock.MagicMock(spec=Robot)
    self.robot.build_move_joint_task.side_effect = _make_mock_node_builder(
      "Move Joint"
    )
    self.robot.build_move_cartesian_task.side_effect = _make_mock_node_builder(
      "Move Cartesian"
    )
    self.robot.build_move_blended_cartesian_task.side_effect = (
      _make_mock_node_builder("Move Blended")
    )
    self.robot.build_move_relative_cartesian_task.side_effect = (
      _make_mock_node_builder("Move Relative")
    )
    self.robot.build_move_to_contact_task.side_effect = _make_mock_node_builder(
      "Move Contact"
    )
    self.robot.build_attach_object_task.side_effect = _make_mock_node_builder(
      "Attach Object"
    )
    self.robot.build_detach_object_task.side_effect = _make_mock_node_builder(
      "Detach Object"
    )

    self.gripper = mock.MagicMock(spec=GripperInterface)
    self.gripper.build_open_task.side_effect = _make_mock_node_builder(
      "Open Gripper"
    )
    self.gripper.build_close_task.side_effect = _make_mock_node_builder(
      "Close Gripper"
    )

    self.machine = mock.MagicMock(spec=CncMachineInterface)
    self.machine.build_open_door_task.side_effect = _make_mock_node_builder(
      "Open Door"
    )
    self.machine.build_close_door_task.side_effect = _make_mock_node_builder(
      "Close Door"
    )
    self.machine.build_open_vise_task.side_effect = _make_mock_node_builder(
      "Open Vise"
    )
    self.machine.build_close_vise_task.side_effect = _make_mock_node_builder(
      "Close Vise"
    )
    self.machine.build_trigger_cycle_task.side_effect = _make_mock_node_builder(
      "Trigger Cycle"
    )
    self.machine.build_wait_cycle_complete_task.side_effect = (
      _make_mock_node_builder("Wait Cycle")
    )

    self.vision = mock.MagicMock(spec=VisionInterface)
    self.vision.build_capture_image_task.side_effect = _make_mock_node_builder(
      "Capture Image"
    )
    self.vision.build_perception_and_spawn_task.side_effect = (
      _make_mock_node_builder("Perception Pipeline")
    )

    self.infeed_strategy = PerceptionInfeedStrategy(
      config=self.config.vision,
      view_frame_name=self.config.frames.view_frame,
    )

  def _build_master_tree(self, num_cycles: int, tree_name: str = "Test Tree"):
    return build_machine_tending_behavior_tree(
      robot=self.robot,
      gripper=self.gripper,
      machine=self.machine,
      vision=self.vision,
      infeed_strategy=self.infeed_strategy,
      config=self.config,
      num_cycles_override=num_cycles,
      tree_name=tree_name,
    )

  def test_build_master_behavior_tree_single_cycle(self):
    tree = self._build_master_tree(
      num_cycles=1, tree_name="Test Single Cycle Master Tree"
    )
    self.assertIsNotNone(tree)
    self.assertEqual(tree.name, "Test Single Cycle Master Tree")
    self.assertIsInstance(tree.root, bt.Sequence)
    self.assertEqual(len(tree.root.children), 5)

  def test_mesh_pick_uses_linear_contacts_not_touchdown_or_preclose_retract(
    self,
  ):
    planner = _FakeGraspPlanner()
    planner.uses_contact_touchdown = False
    tree = build_pick_from_infeed_subtree(
      self.robot,
      self.gripper,
      self.vision,
      self.infeed_strategy,
      self.config,
      grasp_planner=planner,
    )
    self.vision.build_perception_and_spawn_task.assert_called_once()
    self.assertFalse(
      self.vision.build_perception_and_spawn_task.call_args.kwargs[
        "publish_grasp_frames"
      ]
    )
    self.robot.build_move_to_contact_task.assert_not_called()
    self.robot.build_move_relative_cartesian_task.assert_not_called()
    names = [node.name for node in tree.children]
    # The planner checks the open jaws, so they open before planning.
    self.assertLess(
      names.index("Open Gripper"), names.index(_FAKE_PLANNER_TASK_NAME)
    )
    self.assertLess(
      names.index("Approach Mesh Contact Pose"),
      names.index("Close Gripper (Grasp Part)"),
    )

  def test_build_master_behavior_tree_repeat_cycles(self):
    tree = self._build_master_tree(num_cycles=4)
    self.assertIsInstance(tree.root, bt.Loop)
    self.assertEqual(tree.root.max_times, 4)

  def test_build_master_behavior_tree_continuous_loop(self):
    tree = self._build_master_tree(num_cycles=0)
    self.assertIsInstance(tree.root, bt.Loop)
    self.assertEqual(tree.root.max_times, 0)

  def test_build_infeed_pick_subtree_with_machine_prep(self):
    pick_subtree = build_pick_from_infeed_subtree(
      robot=self.robot,
      gripper=self.gripper,
      vision=self.vision,
      infeed_strategy=self.infeed_strategy,
      config=self.config,
      machine=self.machine,
    )

    self.assertIsNotNone(pick_subtree)
    self.assertEqual(len(pick_subtree.children), 12)
    self.machine.build_open_door_task.assert_called_once_with(
      name="Open CNC Door"
    )
    self.machine.build_open_vise_task.assert_called_once_with(
      name="Open CNC Vise"
    )
    self.vision.build_perception_and_spawn_task.assert_called_once_with(
      approach_offset_z=0.08,
      parent_object="root",
      pregrasp_frame_name="pre_grasp",
      grasp_frame_name="grasp",
      tool_object_name="gripper",
      tool_frame_name="tool_frame",
      publish_grasp_frames=True,
      name="Perception & Dynamic Grasp Frame Update Pipeline",
    )
    self.robot.build_attach_object_task.assert_called_once_with(
      object_name="raw_stock_2x3x5",
      name="Attach raw_stock_2x3x5 to Gripper",
    )
    self.robot.build_move_relative_cartesian_task.assert_called_once_with(
      translation=(0.0, 0.0, -0.015),
      motion_type="LINEAR",
      excluded_collision_pairs=[("gripper", "raw_stock_2x3x5")],
      name="Infeed Pick: Linear Retract (1.5 cm, -Z Tool)",
    )

  def test_build_infeed_pick_subtree_runs_grasp_planner_after_perception(self):
    planner = _FakeGraspPlanner()

    pick_subtree = build_pick_from_infeed_subtree(
      robot=self.robot,
      gripper=self.gripper,
      vision=self.vision,
      infeed_strategy=self.infeed_strategy,
      config=self.config,
      machine=self.machine,
      grasp_planner=planner,
    )

    # Exactly one task more than the cuboid-center subtree above.
    self.assertEqual(len(pick_subtree.children), 13)
    self.assertEqual(
      planner.calls,
      [
        {
          "workpiece_object_name": "raw_stock_2x3x5",
          "parent_object": "root",
          "grasp_frame_name": "grasp",
          "pregrasp_frame_name": "pre_grasp",
        }
      ],
    )

    # The planner owns the grasp frames, so the heuristic must not also write
    # them; perception still localizes the part.
    perception_call = self.vision.build_perception_and_spawn_task.call_args
    self.assertFalse(perception_call.kwargs["publish_grasp_frames"])

    # The planner refines a pose that perception has already established, so
    # it must run after the perception pipeline and before the gripper opens.
    child_names = [child.name for child in pick_subtree.children]
    self.assertEqual(
      child_names.index(_FAKE_PLANNER_TASK_NAME),
      child_names.index("Perception & Dynamic Grasp Frame Update Pipeline") + 1,
    )
    self.assertLess(
      child_names.index(_FAKE_PLANNER_TASK_NAME),
      child_names.index("Open Gripper"),
    )

  def test_build_infeed_pick_subtree_rejects_planner_without_perception(self):
    grid_strategy = mock.MagicMock(spec=InfeedStrategy)
    grid_strategy.mode = InfeedMode.GRID

    with self.assertRaises(ValueError):
      build_pick_from_infeed_subtree(
        robot=self.robot,
        gripper=self.gripper,
        vision=self.vision,
        infeed_strategy=grid_strategy,
        config=self.config,
        machine=self.machine,
        grasp_planner=_FakeGraspPlanner(),
      )

  def test_build_master_behavior_tree_forwards_grasp_planner(self):
    planner = _FakeGraspPlanner()

    build_machine_tending_behavior_tree(
      robot=self.robot,
      gripper=self.gripper,
      machine=self.machine,
      vision=self.vision,
      infeed_strategy=self.infeed_strategy,
      config=self.config,
      num_cycles_override=1,
      grasp_planner=planner,
    )

    self.assertLen(planner.calls, 1)

  def test_build_load_machine_subtree_steps_and_detachment(self):
    load_subtree = build_load_machine_subtree(
      robot=self.robot,
      gripper=self.gripper,
      machine=self.machine,
      config=self.config,
    )

    self.assertIsNotNone(load_subtree)
    self.assertEqual(len(load_subtree.children), 8)
    child_names = [c.name for c in load_subtree.children]
    self.assertLess(
      child_names.index("Release Part in Vise"),
      child_names.index("Detach raw_stock_2x3x5 from Gripper"),
    )
    self.assertLess(
      child_names.index("Detach raw_stock_2x3x5 from Gripper"),
      child_names.index(
        "Blended Exit from Vise (vise_pre_place -> machine_approach)"
      ),
    )
    self.assertLess(
      child_names.index(
        "Blended Exit from Vise (vise_pre_place -> machine_approach)"
      ),
      child_names.index("Clamp CNC Vise"),
    )
    self.assertEqual(self.robot.build_move_blended_cartesian_task.call_count, 2)
    self.robot.build_move_blended_cartesian_task.assert_any_call(
      target_frames=[
        ("root", "transit"),
        ("root", "machine_approach"),
        ("root", "vise_pre_place"),
        ("root", "vise_place"),
      ],
      motion_type=["ANY", "ANY", "ANY", "LINEAR"],
      target_frame_offset=((0.0, 0.0, -0.035), (0.0, 0.0, 0.0, 1.0)),
      excluded_collision_pairs=[
        ("raw_stock_2x3x5", "schunk_egp_64nnb"),
        ("gripper", "schunk_egp_64nnb"),
        ("gripper", "raw_stock_2x3x5"),
      ],
      name="Load Vise: Blended Approach to Standoff (root/vise_place)",
    )
    self.robot.build_move_cartesian_task.assert_any_call(
      target_frame_name="vise_place",
      target_object_name="root",
      motion_type="LINEAR",
      allow_tool_z_rotation=False,
      cone_opening_half_angle=0.0,
      moving_frame_offset=None,
      target_frame_offset=((0.0, 0.0, -0.015), (0.0, 0.0, 0.0, 1.0)),
      excluded_collision_pairs=[
        ("raw_stock_2x3x5", "schunk_egp_64nnb"),
        ("gripper", "schunk_egp_64nnb"),
        ("gripper", "raw_stock_2x3x5"),
      ],
      name="Load Vise: Fallback Linear Seat (root/vise_place)",
    )
    self.robot.build_detach_object_task.assert_called_once_with(
      object_name="raw_stock_2x3x5",
      name="Detach raw_stock_2x3x5 from Gripper",
    )

  def test_build_load_machine_subtree_exact_contact_planner_strips_retract_lift(
    self,
  ):
    planner = _FakeGraspPlanner()
    planner.uses_contact_touchdown = False
    build_load_machine_subtree(
      robot=self.robot,
      gripper=self.gripper,
      machine=self.machine,
      config=self.config,
      grasp_planner=planner,
    )
    expected_standoff = -float(self.config.cycle.standoff_distance_meters)
    self.robot.build_move_blended_cartesian_task.assert_any_call(
      target_frames=[
        ("root", "transit"),
        ("root", "machine_approach"),
        ("root", "vise_pre_place"),
        ("root", "vise_place"),
      ],
      motion_type=["ANY", "ANY", "ANY", "LINEAR"],
      target_frame_offset=(
        (0.0, 0.0, expected_standoff),
        (0.0, 0.0, 0.0, 1.0),
      ),
      excluded_collision_pairs=[
        ("raw_stock_2x3x5", "schunk_egp_64nnb"),
        ("gripper", "schunk_egp_64nnb"),
        ("gripper", "raw_stock_2x3x5"),
      ],
      name="Load Vise: Blended Approach to Standoff (root/vise_place)",
    )
    self.robot.build_move_cartesian_task.assert_any_call(
      target_frame_name="vise_place",
      target_object_name="root",
      motion_type="LINEAR",
      allow_tool_z_rotation=False,
      cone_opening_half_angle=0.0,
      moving_frame_offset=None,
      target_frame_offset=None,
      excluded_collision_pairs=[
        ("raw_stock_2x3x5", "schunk_egp_64nnb"),
        ("gripper", "schunk_egp_64nnb"),
        ("gripper", "raw_stock_2x3x5"),
      ],
      name="Load Vise: Fallback Linear Seat (root/vise_place)",
    )

  def test_build_machining_handshake_subtree_steps(self):
    machining_subtree = build_machining_handshake_subtree(
      robot=self.robot,
      machine=self.machine,
      config=self.config,
    )

    self.assertIsNotNone(machining_subtree)
    self.assertEqual(len(machining_subtree.children), 3)
    self.robot.build_move_cartesian_task.assert_not_called()
    self.machine.build_close_door_task.assert_called_once_with(
      name="Close CNC Door"
    )
    self.machine.build_trigger_cycle_task.assert_called_once_with(
      name="Trigger CNC Cycle Start"
    )
    self.machine.build_wait_cycle_complete_task.assert_called_once_with(
      timeout_seconds=self.config.cycle.machining_timeout_seconds,
      name="Wait for CNC Cycle Complete",
    )

  def test_build_unload_machine_subtree_steps_and_attachment(self):
    unload_subtree = build_unload_machine_subtree(
      robot=self.robot,
      gripper=self.gripper,
      machine=self.machine,
      config=self.config,
    )

    self.assertIsNotNone(unload_subtree)
    self.assertEqual(len(unload_subtree.children), 7)
    child_names = [c.name for c in unload_subtree.children]
    self.assertLess(
      child_names.index("Grasp Machined Part"),
      child_names.index("Open CNC Vise"),
    )
    self.assertLess(
      child_names.index("Attach raw_stock_2x3x5 to Gripper"),
      child_names.index("Open CNC Vise"),
    )
    self.robot.build_attach_object_task.assert_called_once_with(
      object_name="raw_stock_2x3x5",
      name="Attach raw_stock_2x3x5 to Gripper",
    )
    self.robot.build_move_relative_cartesian_task.assert_called_once_with(
      translation=(0.0, 0.0, -0.015),
      motion_type="LINEAR",
      excluded_collision_pairs=[
        ("raw_stock_2x3x5", "schunk_egp_64nnb"),
        ("gripper", "schunk_egp_64nnb"),
        ("gripper", "raw_stock_2x3x5"),
      ],
      name="Unload Vise: Linear Retract (1.5 cm, -Z Tool)",
    )
    self.assertEqual(self.robot.build_move_blended_cartesian_task.call_count, 2)

  def test_mesh_unload_plans_the_repick_instead_of_touching_down(self):
    planner = _FakeGraspPlanner()
    planner.uses_contact_touchdown = False
    unload_subtree = build_unload_machine_subtree(
      robot=self.robot,
      gripper=self.gripper,
      machine=self.machine,
      config=self.config,
      grasp_planner=planner,
    )

    self.robot.build_move_to_contact_task.assert_not_called()
    self.assertEqual(
      planner.calls,
      [
        {
          "workpiece_object_name": "raw_stock_2x3x5",
          "parent_object": self.config.frames.parent_object,
          "grasp_frame_name": f"{self.config.frames.grasp_frame}_unload",
          "pregrasp_frame_name": f"{self.config.frames.pregrasp_frame}_unload",
        }
      ],
    )
    names = [c.name for c in unload_subtree.children]
    self.assertLess(
      names.index("Open Gripper for Unload"), names.index("Plan Unload Grasp")
    )
    self.assertLess(
      names.index("Approach Unload Contact Pose"),
      names.index("Grasp Machined Part"),
    )
    self.assertEqual(
      self.robot.build_move_cartesian_task.call_args.kwargs[
        "target_frame_name"
      ],
      f"{self.config.frames.grasp_frame}_unload",
    )
    retract = self.robot.build_move_blended_cartesian_task.call_args.kwargs
    self.assertEqual(
      retract["target_frames"][0],
      (
        self.config.frames.parent_object,
        f"{self.config.frames.pregrasp_frame}_unload",
      ),
    )

    # Return still targets the infeed frames, even with placement shifting off.
    self.config = dataclasses.replace(
      self.config,
      cycle=dataclasses.replace(self.config.cycle, return_shift=None),
    )
    self.robot.reset_mock()
    build_return_to_infeed_subtree(self.robot, self.gripper, self.config)
    targets = {
      call.kwargs["target_frame_name"]
      for call in self.robot.build_move_cartesian_task.call_args_list
    }
    self.assertIn(self.config.frames.grasp_frame, targets)
    self.assertNotIn(f"{self.config.frames.grasp_frame}_unload", targets)

  def test_touchdown_planner_keeps_the_unload_touchdown(self):
    planner = _FakeGraspPlanner()
    build_unload_machine_subtree(
      robot=self.robot,
      gripper=self.gripper,
      machine=self.machine,
      config=self.config,
      grasp_planner=planner,
    )

    self.assertEmpty(planner.calls)
    self.robot.build_move_to_contact_task.assert_called()

  def test_mesh_return_corrects_the_grip_after_shift_without_retract_offset(
    self,
  ):
    self.config = load_app_config("configs/lab_bb_01/app_config.yaml")
    planner = _FakeGraspPlanner()
    planner.uses_contact_touchdown = False
    with mock.patch(
      "src.behaviors.return_infeed.create_seated_approach_tasks",
      wraps=create_seated_approach_tasks,
    ) as seating:
      tree = build_return_to_infeed_subtree(
        self.robot, self.gripper, self.config, grasp_planner=planner
      )
    self.assertEqual(tree.children[0].name, "0. Shift Return Placement Frame")
    self.assertIn(
      "update_mesh_return_frames(context, params)",
      tree.children[1].proto.task.execute_code.python_code.function_body,
    )
    args = seating.call_args.kwargs
    self.assertEqual(args["frame_name"], "grasp_return")
    self.assertAlmostEqual(args["touchdown"].standoff_m, 0.05)
    self.assertEqual(args["touchdown"].force_n, 5.0)
    self.assertEqual(args["touchdown"].timeout_s, 20.0)
    self.assertAlmostEqual(self.config.return_touchdown.standoff_m, 0.065)
    fallback = self.robot.build_move_cartesian_task.call_args.kwargs
    self.assertEqual(fallback["target_frame_name"], "grasp_return")
    # Legacy returns seat 15 mm above the frame; the solved mesh frame needs none.
    self.assertIsNone(fallback["target_frame_offset"])

  def test_build_return_to_infeed_subtree_steps_and_detachment(self):
    return_subtree = build_return_to_infeed_subtree(
      robot=self.robot,
      gripper=self.gripper,
      config=self.config,
    )

    self.assertIsNotNone(return_subtree)
    self.assertEqual(len(return_subtree.children), 7)
    shift_node = return_subtree.children[0]
    self.assertEqual(shift_node.name, "0. Shift Return Placement Frame")
    self.assertIn(
      "randomize_placement_frame(context, params)",
      shift_node.proto.task.execute_code.python_code.function_body,
    )
    self.assertEqual(self.robot.build_move_blended_cartesian_task.call_count, 2)
    self.robot.build_detach_object_task.assert_called_once_with(
      object_name="raw_stock_2x3x5",
      name="Detach raw_stock_2x3x5 from Gripper",
    )
    expected_collision_pairs = [
      ("gripper", "raw_stock_2x3x5"),
      ("enclosure", "raw_stock_2x3x5"),
      ("gripper", "enclosure"),
    ]
    self.assertEqual(self.robot.build_move_cartesian_task.call_count, 3)
    self.robot.build_move_cartesian_task.assert_any_call(
      target_frame_name="grasp",
      target_object_name="root",
      motion_type="LINEAR",
      allow_tool_z_rotation=False,
      cone_opening_half_angle=0.0,
      moving_frame_offset=None,
      target_frame_offset=((0.0, 0.0, -0.035), (0.0, 0.0, 0.0, 1.0)),
      excluded_collision_pairs=expected_collision_pairs,
      name="Return Infeed: Linear Approach to Standoff (root/grasp)",
    )
    self.robot.build_move_cartesian_task.assert_any_call(
      target_frame_name="grasp",
      target_object_name="root",
      motion_type="LINEAR",
      allow_tool_z_rotation=False,
      cone_opening_half_angle=0.0,
      moving_frame_offset=None,
      target_frame_offset=((0.0, 0.0, -0.035), (0.0, 0.0, 0.0, 1.0)),
      excluded_collision_pairs=expected_collision_pairs,
      name="Return Infeed: Re-approach Standoff (root/grasp)",
    )
    self.robot.build_move_cartesian_task.assert_any_call(
      target_frame_name="grasp",
      target_object_name="root",
      motion_type="LINEAR",
      allow_tool_z_rotation=False,
      cone_opening_half_angle=0.0,
      moving_frame_offset=None,
      target_frame_offset=((0.0, 0.0, -0.015), (0.0, 0.0, 0.0, 1.0)),
      excluded_collision_pairs=expected_collision_pairs,
      name="Return Infeed: Fallback Linear Seat (root/grasp)",
    )

  def test_seated_approach_touchdown_retry_and_fallback_structure(self):
    tasks = create_seated_approach_tasks(
      robot=self.robot,
      frame_name="grasp",
      parent_object="root",
      touchdown=self.config.pick_touchdown,
      config=self.config,
      label="Infeed Pick",
      excluded_collision_pairs=[("gripper", "raw_stock_2x3x5")],
    )
    self.assertLen(tasks, 2)
    approach_node, touchdown_node = tasks
    self.assertEqual(
      approach_node.name,
      "Infeed Pick: Linear Approach to Standoff (root/grasp)",
    )
    self.assertIsInstance(touchdown_node, bt.Branch)
    self.assertEqual(
      touchdown_node.name, "Infeed Pick: Compliant Touchdown (+Z Tool)"
    )
    self.assertIsInstance(touchdown_node.if_condition, bt.SubTreeCondition)
    retry_node = touchdown_node.if_condition.tree.root
    retract_node = touchdown_node.then_child
    fallback_node = touchdown_node.else_child
    self.assertIsInstance(retry_node, bt.Retry)
    self.assertEqual(retry_node.max_tries, 2)
    self.assertEqual(
      retry_node.name, "Infeed Pick: Compliant Touchdown (+Z Tool) (Retry)"
    )
    self.assertEqual(
      retry_node.child.name, "Infeed Pick: Compliant Touchdown (+Z Tool)"
    )
    self.assertEqual(
      retry_node.recovery.name,
      "Infeed Pick: Re-approach Standoff (root/grasp)",
    )
    self.assertEqual(
      retract_node.name,
      "Infeed Pick: Linear Retract (1.5 cm, -Z Tool)",
    )
    self.assertEqual(
      fallback_node.name, "Infeed Pick: Fallback Linear Seat (root/grasp)"
    )

    direct_task = create_compliant_touchdown_task(
      robot=self.robot,
      touchdown=self.config.pick_touchdown,
      task_name="Direct Touchdown",
    )
    self.assertEqual(direct_task.name, "Direct Touchdown")

    post_task = bt.Task(
      action=bt.PythonScript(function_body="pass"),
      name="Direct Retract",
    )
    no_fallback_seq = create_compliant_touchdown_task(
      robot=self.robot,
      touchdown=self.config.pick_touchdown,
      task_name="Touchdown No Fallback",
      max_tries=2,
      post_touchdown_task=post_task,
    )
    self.assertIsInstance(no_fallback_seq, bt.Sequence)
    self.assertEqual(no_fallback_seq.name, "Touchdown No Fallback")
    self.assertLen(no_fallback_seq.children, 2)
    self.assertIsInstance(no_fallback_seq.children[0], bt.Retry)
    self.assertEqual(
      no_fallback_seq.children[0].name, "Touchdown No Fallback (Retry)"
    )
    self.assertEqual(no_fallback_seq.children[1].name, "Direct Retract")

  def test_build_master_behavior_tree_without_cnc_machine(self):
    lab_config = load_app_config("configs/lab_bb_01/app_config.yaml")
    tree = build_machine_tending_behavior_tree(
      robot=self.robot,
      gripper=self.gripper,
      machine=None,
      vision=self.vision,
      infeed_strategy=self.infeed_strategy,
      config=lab_config,
      num_cycles_override=1,
    )
    self.assertIsNotNone(tree)
    self.assertIsInstance(tree.root, bt.Sequence)
    self.assertEqual(len(tree.root.children), 5)
    self.vision.build_perception_and_spawn_task.assert_called_once_with(
      approach_offset_z=lab_config.cycle.approach_offset_z,
      parent_object="root",
      pregrasp_frame_name="pre_grasp",
      grasp_frame_name="grasp",
      tool_object_name="gripper",
      tool_frame_name="tool_frame",
      publish_grasp_frames=True,
      name="Perception & Dynamic Grasp Frame Update Pipeline",
    )
    retract_m = lab_config.cycle.retract_distance_meters
    self.robot.build_move_relative_cartesian_task.assert_any_call(
      translation=(0.0, 0.0, -retract_m),
      motion_type="LINEAR",
      excluded_collision_pairs=[
        ("gripper", "raw_stock_2x3x5"),
        ("enclosure", "raw_stock_2x3x5"),
        ("gripper", "enclosure"),
      ],
      name=f"Unload Vise: Linear Retract ({retract_m * 100:.1f} cm, -Z Tool)",
    )
    self.machine.build_open_door_task.assert_not_called()
    self.machine.build_close_door_task.assert_not_called()
    self.machine.build_open_vise_task.assert_not_called()
    self.machine.build_close_vise_task.assert_not_called()
    self.machine.build_trigger_cycle_task.assert_not_called()
    self.machine.build_wait_cycle_complete_task.assert_not_called()

  def test_all_subtrees_have_unique_child_names_and_no_legacy_prefixes(self):
    tree = self._build_master_tree(num_cycles=1)
    for subtree in tree.root.children:
      child_names = [child.name for child in subtree.children]
      self.assertEqual(
        len(child_names),
        len(set(child_names)),
        f"Duplicate child task names in {subtree.name}: {child_names}",
      )
      for name in child_names:
        self.assertNotIn("Step ", name)
        self.assertNotIn("Prep:", name)


# ---------------------------------------------------------------------------
# Tier 1 + Tier 2 Hermetic Proto Serialization & Solution Contract Tests
# ---------------------------------------------------------------------------

_SCALAR_PROTO_TYPES: dict[str, int] = {
  "double": descriptor_pb2.FieldDescriptorProto.TYPE_DOUBLE,
  "float": descriptor_pb2.FieldDescriptorProto.TYPE_FLOAT,
  "int64": descriptor_pb2.FieldDescriptorProto.TYPE_INT64,
  "uint64": descriptor_pb2.FieldDescriptorProto.TYPE_UINT64,
  "int32": descriptor_pb2.FieldDescriptorProto.TYPE_INT32,
  "fixed64": descriptor_pb2.FieldDescriptorProto.TYPE_FIXED64,
  "fixed32": descriptor_pb2.FieldDescriptorProto.TYPE_FIXED32,
  "bool": descriptor_pb2.FieldDescriptorProto.TYPE_BOOL,
  "string": descriptor_pb2.FieldDescriptorProto.TYPE_STRING,
  "bytes": descriptor_pb2.FieldDescriptorProto.TYPE_BYTES,
  "uint32": descriptor_pb2.FieldDescriptorProto.TYPE_UINT32,
  "sfixed32": descriptor_pb2.FieldDescriptorProto.TYPE_SFIXED32,
  "sfixed64": descriptor_pb2.FieldDescriptorProto.TYPE_SFIXED64,
  "sint32": descriptor_pb2.FieldDescriptorProto.TYPE_SINT32,
  "sint64": descriptor_pb2.FieldDescriptorProto.TYPE_SINT64,
}


def _find_runfile(suffix: str) -> str:
  """Resolves a data dependency file from the Bazel test runfiles tree."""
  candidates = [
    suffix,
    os.path.join("..", suffix),
    os.path.join("..", "intrinsic-core+", suffix),
  ]
  test_srcdir = os.environ.get("TEST_SRCDIR") or os.environ.get(
    "PYTHON_RUNFILES"
  )
  if test_srcdir:
    candidates.extend(
      [
        os.path.join(test_srcdir, "_main", suffix),
        os.path.join(test_srcdir, "intrinsic-core+", suffix),
        os.path.join(test_srcdir, suffix),
      ]
    )
  for candidate in candidates:
    if os.path.exists(candidate):
      return candidate

  search_roots = [r for r in (test_srcdir, "..", ".") if r and os.path.isdir(r)]
  for root in search_roots:
    for dirpath, _, filenames in os.walk(root):
      for fname in filenames:
        full_path = os.path.join(dirpath, fname)
        if full_path.endswith(suffix):
          return full_path
  raise FileNotFoundError(f"Could not find runfile matching '{suffix}'.")


def _find_all_runfiles(suffixes: tuple[str, ...]) -> list[str]:
  """Finds all files in the Bazel runfiles tree matching any of `suffixes`."""
  test_srcdir = os.environ.get("TEST_SRCDIR") or os.environ.get(
    "PYTHON_RUNFILES"
  )
  search_roots = [r for r in (test_srcdir, "..", ".") if r and os.path.isdir(r)]
  found: dict[str, str] = {}
  for root in search_roots:
    for dirpath, _, filenames in os.walk(root):
      for fname in filenames:
        if fname.endswith(suffixes):
          full_path = os.path.join(dirpath, fname)
          found[os.path.realpath(full_path)] = full_path
  return list(found.values())


def _extract_top_level_proto_messages(schema: str) -> list[tuple[str, str]]:
  """Extracts `(message_name, message_body)` pairs respecting balanced `{}` braces."""
  messages: list[tuple[str, str]] = []
  idx = 0
  for match in re.finditer(r"\bmessage\s+(\w+)\s*\{", schema):
    if match.start() < idx:
      continue
    msg_name = match.group(1)
    body_start = match.end()
    depth = 1
    pos = body_start
    while pos < len(schema) and depth > 0:
      if schema[pos] == "{":
        depth += 1
      elif schema[pos] == "}":
        depth -= 1
      pos += 1
    if depth == 0:
      messages.append((msg_name, schema[body_start : pos - 1]))
      idx = pos
  return messages


def _set_proto_field_type(
  field_desc: descriptor_pb2.FieldDescriptorProto, ftype: str
) -> None:
  if ftype in _SCALAR_PROTO_TYPES:
    field_desc.type = _SCALAR_PROTO_TYPES[ftype]
  else:
    field_desc.type = descriptor_pb2.FieldDescriptorProto.TYPE_MESSAGE
    field_desc.type_name = ftype


class FakeProtoBuilderStub:
  """In-process gRPC stub replacement for ProtoBuilder.Compile, Compose & GetWellKnownTypes."""

  def GetWellKnownTypes(
    self, request: proto_builder_pb2.GetWellKnownTypesRequest
  ) -> proto_builder_pb2.GetWellKnownTypesResponse:
    del request
    return proto_builder_pb2.GetWellKnownTypesResponse()

  def Compose(
    self, request: proto_builder_pb2.ProtoComposeRequest
  ) -> proto_builder_pb2.ProtoComposeResponse:
    file_proto = descriptor_pb2.FileDescriptorProto(
      name=request.proto_filename,
      package=request.proto_package,
      syntax="proto3",
      message_type=request.input_descriptor,
    )
    fds = descriptor_pb2.FileDescriptorSet(file=[file_proto])
    return proto_builder_pb2.ProtoComposeResponse(file_descriptor_set=fds)

  def Compile(
    self, request: proto_builder_pb2.ProtoCompileRequest
  ) -> proto_builder_pb2.ProtoCompileResponse:
    schema = request.proto_schema
    pkg_match = re.search(r"package\s+([a-zA-Z0-9_.]+)\s*;", schema)
    package_name = pkg_match.group(1) if pkg_match else ""

    file_proto = descriptor_pb2.FileDescriptorProto(
      name=request.proto_filename,
      package=package_name,
      syntax="proto3",
    )
    for msg_name, body in _extract_top_level_proto_messages(schema):
      msg_desc = file_proto.message_type.add(name=msg_name)
      # Strip bracketed field option blocks `[...] ` before parsing declarations
      clean_body = re.sub(r"\[[^\];]*\]", "", body)
      for raw_stmt in clean_body.split(";"):
        lines = [
          ln.strip()
          for ln in raw_stmt.splitlines()
          if ln.strip() and not ln.strip().startswith("//")
        ]
        if not lines:
          continue
        stmt = " ".join(lines)

        map_match = re.match(
          r"map<\s*([a-zA-Z0-9_.]+)\s*,\s*([a-zA-Z0-9_.]+)\s*>\s+(\w+)\s*=\s*(\d+)",
          stmt,
        )
        if map_match:
          key_type, val_type, fname, fnum = map_match.groups()
          entry_name = (
            "".join(part.capitalize() for part in fname.split("_")) + "Entry"
          )
          entry_desc = msg_desc.nested_type.add(name=entry_name)
          entry_desc.options.map_entry = True
          key_field = entry_desc.field.add(
            name="key",
            number=1,
            label=descriptor_pb2.FieldDescriptorProto.LABEL_OPTIONAL,
          )
          _set_proto_field_type(key_field, key_type)
          val_field = entry_desc.field.add(
            name="value",
            number=2,
            label=descriptor_pb2.FieldDescriptorProto.LABEL_OPTIONAL,
          )
          _set_proto_field_type(val_field, val_type)

          field_desc = msg_desc.field.add(
            name=fname,
            number=int(fnum),
            label=descriptor_pb2.FieldDescriptorProto.LABEL_REPEATED,
            type=descriptor_pb2.FieldDescriptorProto.TYPE_MESSAGE,
            type_name=entry_name,
          )
          continue

        field_match = re.match(
          r"(?:(repeated|optional)\s+)?([a-zA-Z0-9_.]+)\s+(\w+)\s*=\s*(\d+)",
          stmt,
        )
        if not field_match:
          continue
        qualifier, ftype, fname, fnum = field_match.groups()
        field_desc = msg_desc.field.add(
          name=fname,
          number=int(fnum),
        )
        if qualifier == "repeated":
          field_desc.label = descriptor_pb2.FieldDescriptorProto.LABEL_REPEATED
        else:
          field_desc.label = descriptor_pb2.FieldDescriptorProto.LABEL_OPTIONAL
        _set_proto_field_type(field_desc, ftype)

    fds = descriptor_pb2.FileDescriptorSet(file=[file_proto])
    return proto_builder_pb2.ProtoCompileResponse(file_descriptor_set=fds)


def _make_resource_handle(
  name: str, capabilities: tuple[str, ...]
) -> provided.ResourceHandle:
  proto = resource_handle_pb2.ResourceHandle(name=name)
  for cap in capabilities:
    proto.resource_data[cap].SetInParent()
  return provided.ResourceHandle(proto)


class _FakeWorld:
  """Hermetic SBL object world populated from LocalSolution instances."""

  def __init__(self, object_names: tuple[str, ...]) -> None:
    ur_proto = object_world_service_pb2.Object(
      id="ur_module_id",
      name="ur_module",
      name_is_global_alias=True,
      type=object_world_service_pb2.ObjectType.KINEMATIC_OBJECT,
      object_component=object_world_service_pb2.ObjectComponent(),
      kinematic_object_component=object_world_service_pb2.KinematicObjectComponent(),
    )
    ur_proto.kinematic_object_component.named_joint_configurations.add(
      name="home",
      joint_positions=[0.0, -1.57, 1.57, -1.57, -1.57, 0.0],
    )
    self._objects: dict[str, object_world_resources.WorldObject] = {}
    for obj_name in object_names:
      if obj_name == "ur_module":
        self._objects["ur_module"] = object_world_resources.KinematicObject(
          ur_proto, stub=None
        )
        continue
      obj_proto = object_world_service_pb2.Object(
        id=f"{obj_name}_id",
        name=obj_name,
        name_is_global_alias=True,
        type=object_world_service_pb2.ObjectType.PHYSICAL_OBJECT,
        object_component=object_world_service_pb2.ObjectComponent(),
      )
      self._objects[obj_name] = object_world_resources.WorldObject(
        obj_proto, stub=None
      )

  def __getattr__(self, name: str) -> object_world_resources.WorldObject:
    if name in self._objects:
      return self._objects[name]
    raise AttributeError(f"World object '{name}' not found in FakeWorld.")

  def __getitem__(self, name: str) -> object_world_resources.WorldObject:
    if name in self._objects:
      return self._objects[name]
    raise KeyError(f"World object '{name}' not found in FakeWorld.")

  def __contains__(self, name: str) -> bool:
    return name in self._objects


class _FakeResources:
  """Mimics intrinsic.solutions.internal.resources.Resources (raises KeyError on missing)."""

  def __init__(self, handles: dict[str, provided.ResourceHandle]) -> None:
    self._resources = dict(handles)

  def __getattr__(self, name: str) -> provided.ResourceHandle:
    return self._resources[name]

  def __getitem__(self, name: str) -> provided.ResourceHandle:
    return self._resources[name]


class _SkillNamespace:
  """Nested skill namespace (e.g., solution.skills.ai.intrinsic.<skill>)."""

  def __init__(self, skill_classes: dict[str, type[Any]]) -> None:
    self.ai = mock.MagicMock()
    self.ai.intrinsic = mock.MagicMock()
    # Explicitly set dio_wait_for_input to None because DioCncMachine falls back
    # to dio_read_input when dio_wait_for_input is not in omts_solution.
    self.ai.intrinsic.dio_wait_for_input = None
    for skill_id, cls in skill_classes.items():
      _, _, short_name = skill_id.rpartition(".")
      setattr(self.ai.intrinsic, short_name, cls)


class FakeSolution:
  """Hermetic SBL Solution backed by real protobuf descriptors and GeneratedSkill classes."""

  def __init__(
    self,
    skill_infos: dict[str, skill_generation.SkillInfoImpl],
    world_objects: tuple[str, ...],
  ) -> None:
    self.proto_builder = pb.ProtoBuilder(stub=FakeProtoBuilderStub())
    self.world = _FakeWorld(world_objects)

    # Note: ur_module intentionally has RobotCalibrationDataService (NOT Icon2AdioPart)
    # to mirror omts_solution in production, while icon provides Icon2AdioPart.
    all_capabilities = {
      "ur_module": ("intrinsic_proto.world.RobotCalibrationDataService",),
      "icon": (
        "Icon2AdioPart",
        "intrinsic_proto.icon.v1.IconApi",
        "Icon2PositionPart",
        "Icon2ForceControlPart",
        "Icon2ForceTorqueSensorPart",
      ),
      "motion_planner_service": (
        "intrinsic_proto.motion_planning.MotionPlannerService",
      ),
      "world_service": ("intrinsic_proto.world.ObjectWorldService",),
      "orbbec_camera": ("CameraConfig",),
      "nvidia_pose_estimator_service": (
        "intrinsic_proto.perception.v1.PoseEstimationService",
      ),
      "schunk_egp_64nnb": (
        "intrinsic_proto.eoat.PinchGripper",
        "intrinsic_proto.services.v1.ServiceState",
      ),
    }
    gripper_caps: set[str] = set()
    if "ai.intrinsic.gripper_cmd_skill" in skill_infos:
      for selector in skill_infos[
        "ai.intrinsic.gripper_cmd_skill"
      ].resource_selectors.values():
        gripper_caps.update(selector.capability_names)
    if gripper_caps:
      all_capabilities["hande_gripper"] = tuple(sorted(gripper_caps))

    active_instances = set(world_objects) | {"world_service"}
    handle_map = {
      name: _make_resource_handle(name, caps)
      for name, caps in all_capabilities.items()
      if name in active_instances
    }
    self.resources = _FakeResources(handle_map)

    skill_classes: dict[str, type[Any]] = {}
    for skill_id, info in skill_infos.items():
      compat_map: dict[str, provided.ResourceList] = {}
      for slot, selector in info.resource_selectors.items():
        slot_param = (
          slot + skill_utils.RESOURCE_SLOT_DECONFLICT_SUFFIX
          if slot in info.field_names
          else slot
        )
        req_caps = set(selector.capability_names)
        matching = [
          h for h in handle_map.values() if req_caps.issubset(set(h.types))
        ]
        compat_map[slot_param] = sbl_resources.ResourceListImpl(matching)
      skill_classes[skill_id] = skill_generation.gen_skill_class(
        info, compat_map
      )

    self.skills = _SkillNamespace(skill_classes)


_INTRINSIC_CORE_SKILL_SPECS: dict[
  str, tuple[str, str, dict[str, list[str]]]
] = {
  "ai.intrinsic.move_robot": (
    "MoveRobotParams",
    "MoveRobotResult",
    {
      "arm_part": ["Icon2PositionPart"],
      "motion_planner_service": [
        "intrinsic_proto.motion_planning.MotionPlannerService"
      ],
      "world_service": ["intrinsic_proto.world.ObjectWorldService"],
    },
  ),
  "ai.intrinsic.move_to_contact": (
    "MoveToContactParams",
    "MoveToContactResult",
    {"icon2": ["Icon2ForceControlPart", "Icon2PositionPart"]},
  ),
  "ai.intrinsic.control_pinch_gripper": (
    "PinchGripperCommand",
    "Empty",
    {},
  ),
  "ai.intrinsic.enable_gripper": (
    "EnableGripperParams",
    "Empty",
    {},
  ),
  "ai.intrinsic.attach_object_to_robot": (
    "AttachObjectToRobotParams",
    "Empty",
    {},
  ),
  "ai.intrinsic.detach_object": (
    "DetachObjectParams",
    "Empty",
    {},
  ),
  "ai.intrinsic.dio_set_output": (
    "DioSetOutputParams",
    "Empty",
    {"adio_part": ["Icon2AdioPart"]},
  ),
  "ai.intrinsic.dio_read_input": (
    "DioReadInputParams",
    "DioReadInputResult",
    {"adio_part": ["Icon2AdioPart"]},
  ),
  "ai.intrinsic.update_world": (
    "UpdateWorldParams",
    "Empty",
    {},
  ),
  "ai.intrinsic.capture_images": (
    "CaptureImagesParams",
    "CaptureImagesResult",
    {"camera": ["CameraConfig"]},
  ),
  "ai.intrinsic.estimate_pose_multi_view": (
    "EstimatePoseMultiViewParams",
    "EstimatePoseMultiViewResult",
    {
      "perception": ["intrinsic_proto.perception.v1.PoseEstimationService"],
    },
  ),
}


def _resolve_full_message_name(
  fds: descriptor_pb2.FileDescriptorSet, short_or_full_name: str
) -> str | None:
  """Resolves the exact package-qualified protobuf message name inside a FileDescriptorSet."""
  short_name = short_or_full_name.rpartition(".")[2] or short_or_full_name
  if not short_name or short_name == "Empty":
    return None
  for fd in reversed(fds.file):
    for msg in fd.message_type:
      if msg.name == short_name:
        return f"{fd.package}.{msg.name}" if fd.package else msg.name
  return None


def _load_real_skill_infos() -> dict[str, skill_generation.SkillInfoImpl]:
  """Builds real SkillInfoImpl objects from Bazel-compiled AssetInfo and SkillManifest protos."""
  asset_infos: dict[str, asset_pb2.AssetInfo] = {}
  for path in _find_all_runfiles((".asset_info.binpb",)):
    with open(path, "rb") as f:
      info = asset_pb2.AssetInfo.FromString(f.read())
    if info.id.package and info.id.name:
      asset_infos[f"{info.id.package}.{info.id.name}"] = info

  skill_manifests: dict[str, skill_manifest_pb2.SkillManifest] = {}
  for path in _find_all_runfiles(
    ("_augmented_manifest.pbbin", "_manifest.binpb", "_manifest.pbbin")
  ):
    with open(path, "rb") as f:
      manifest = skill_manifest_pb2.SkillManifest.FromString(f.read())
    if manifest.id.package and manifest.id.name:
      skill_manifests[f"{manifest.id.package}.{manifest.id.name}"] = manifest

  skill_infos: dict[str, skill_generation.SkillInfoImpl] = {}
  for skill_id, asset_info in asset_infos.items():
    if skill_id in skill_manifests:
      manifest = skill_manifests[skill_id]
      param_full_name = manifest.parameter.message_full_name
      return_full_name = manifest.return_type.message_full_name
      default_params = (
        manifest.parameter.default_value
        if manifest.parameter.HasField("default_value")
        else None
      )
      resource_selectors = {
        slot: equipment_pb2.ResourceSelector(
          capability_names=list(sel.capability_names)
        )
        for slot, sel in manifest.dependencies.required_equipment.items()
      }
    elif skill_id in _INTRINSIC_CORE_SKILL_SPECS:
      param_short, return_short, req_equip = _INTRINSIC_CORE_SKILL_SPECS[
        skill_id
      ]
      param_full_name = _resolve_full_message_name(
        asset_info.file_descriptor_set, param_short
      )
      return_full_name = _resolve_full_message_name(
        asset_info.file_descriptor_set, return_short
      )
      default_params = None
      resource_selectors = {
        slot: equipment_pb2.ResourceSelector(capability_names=caps)
        for slot, caps in req_equip.items()
      }
    else:
      continue

    id_version = id_pb2.IdVersion(
      id=id_pb2.Id(package=asset_info.id.package, name=asset_info.id.name),
      version="0.0.1",
    )
    skill_infos[skill_id] = skill_generation.SkillInfoImpl(
      id_version=id_version,
      description=f"Hermetic skill {skill_id}",
      parameter_message_full_name=param_full_name,
      return_value_message_full_name=return_full_name,
      file_descriptor_set=asset_info.file_descriptor_set,
      default_params=default_params,
      recommended_config=None,
      resource_selectors=resource_selectors,
      proto_comments={},
      skill_type=provided.SkillType.REGULAR_SKILL,
      type_url_area=skill_utils.INTRINSIC_TYPE_URL_AREA_ASSETS,
    )
  return skill_infos


def _parse_build_solution_instances(
  build_content: str,
) -> dict[str, tuple[str, ...]]:
  """Parses intrinsic_asset_instance definitions and omts_solution.instances from BUILD."""
  if "assets = _OMTS_SKILL_ASSETS" not in build_content:
    raise AssertionError(
      "omts_solution in BUILD must include _OMTS_SKILL_ASSETS"
    )
  if "skills = _OMTS_SKILL_ASSETS" not in build_content:
    raise AssertionError(
      "omts_solution_manifest in BUILD must reference _OMTS_SKILL_ASSETS"
    )

  instance_names: dict[str, str] = {}
  for match in re.finditer(
    r"intrinsic_asset_instance\(\s*name\s*=\s*\"([^\"]+)\"(.*?)^\)",
    build_content,
    flags=re.DOTALL | re.MULTILINE,
  ):
    target_name, body = match.group(1), match.group(2)
    inst_match = re.search(r"instance_name\s*=\s*\"([^\"]+)\"", body)
    instance_names[f":{target_name}"] = (
      inst_match.group(1) if inst_match else target_name
    )

  sol_match = re.search(
    r"intrinsic_solution\(\s*name\s*=\s*\"omts_solution\"(.*?)^\)",
    build_content,
    flags=re.DOTALL | re.MULTILINE,
  )
  if not sol_match:
    raise AssertionError(
      "intrinsic_solution 'omts_solution' not found in BUILD"
    )
  sol_body = sol_match.group(1)

  # The first select swaps the lab_bb_01 workpiece; its default applies to
  # both cells.
  inst_block_match = re.search(
    r"instances\s*=\s*\[(.*?)\]\s*\+\s*select\(\{[^)]*?\"//conditions:default\"\s*:\s*\[(.*?)\]\s*,?\s*\}\)\s*\+\s*select\(\{\s*\":is_lab_bb_01\"\s*:\s*\[(.*?)\]\s*,\s*\"//conditions:default\"\s*:\s*\[(.*?)\]",
    sol_body,
    flags=re.DOTALL,
  )
  if not inst_block_match:
    raise AssertionError("Could not parse instances block of omts_solution")

  def _extract_names(block: str) -> list[str]:
    resolved = []
    for label in re.findall(r"\"(:[^\"]+)\"", block):
      if label not in instance_names:
        raise AssertionError(
          f"omts_solution references undeclared instance target '{label}'"
        )
      resolved.append(instance_names[label])
    return resolved

  common = (
    ["root"]
    + _extract_names(inst_block_match.group(1))
    + _extract_names(inst_block_match.group(2))
  )
  lab_extra = _extract_names(inst_block_match.group(3))
  omts_extra = _extract_names(inst_block_match.group(4))

  return {
    "omts": tuple(common + omts_extra),
    "lab_bb_01": tuple(common + lab_extra),
  }


def _iter_tree_nodes(
  node: behavior_tree_pb2.BehaviorTree.Node,
) -> list[behavior_tree_pb2.BehaviorTree.Node]:
  """Recursively yields all BehaviorTree.Node protos in a serialized BehaviorTree."""
  nodes = [node]
  if node.HasField("sequence"):
    for child in node.sequence.children:
      nodes.extend(_iter_tree_nodes(child))
  if node.HasField("parallel"):
    for child in node.parallel.children:
      nodes.extend(_iter_tree_nodes(child))
  if node.HasField("selector"):
    for child in node.selector.children:
      nodes.extend(_iter_tree_nodes(child))
    for branch in node.selector.branches:
      if branch.HasField("node"):
        nodes.extend(_iter_tree_nodes(branch.node))
  if node.HasField("fallback"):
    for child in node.fallback.children:
      nodes.extend(_iter_tree_nodes(child))
    for try_branch in node.fallback.tries:
      if try_branch.HasField("node"):
        nodes.extend(_iter_tree_nodes(try_branch.node))
  if node.HasField("loop"):
    if node.loop.HasField("do"):
      nodes.extend(_iter_tree_nodes(node.loop.do))
  if node.HasField("retry"):
    if node.retry.HasField("child"):
      nodes.extend(_iter_tree_nodes(node.retry.child))
    if node.retry.HasField("recovery"):
      nodes.extend(_iter_tree_nodes(node.retry.recovery))
  if node.HasField("branch"):
    if node.branch.HasField("if"):
      cond = getattr(node.branch, "if")
      if cond.HasField("behavior_tree") and cond.behavior_tree.HasField("root"):
        nodes.extend(_iter_tree_nodes(cond.behavior_tree.root))
    if node.branch.HasField("then"):
      nodes.extend(_iter_tree_nodes(node.branch.then))
    if node.branch.HasField("else"):
      nodes.extend(_iter_tree_nodes(getattr(node.branch, "else")))
  if node.HasField("sub_tree") and node.sub_tree.HasField("tree"):
    if node.sub_tree.tree.HasField("root"):
      nodes.extend(_iter_tree_nodes(node.sub_tree.tree.root))
  return nodes


def _assert_platform_feature_flags_support_tree(
  bt_proto: behavior_tree_pb2.BehaviorTree,
  global_values_template_content: str,
) -> None:
  """Verifies platform Helm feature flags satisfy executive requirements of bt_proto."""
  all_nodes = _iter_tree_nodes(bt_proto.root)
  execute_code_nodes = [
    n
    for n in all_nodes
    if n.HasField("task") and n.task.HasField("execute_code")
  ]
  if execute_code_nodes:
    if not re.search(
      r'"enable_python_task_node"\s+true\b', global_values_template_content
    ):
      raise AssertionError(
        f"BehaviorTree '{bt_proto.name}' contains {len(execute_code_nodes)} "
        "bt.PythonScript (execute_code) task node(s), but "
        "@intrinsic-core//intrinsic/kubernetes:global-values-core.yaml.template "
        "does not enable '\"enable_python_task_node\" true' "
        "(regression from intrinsic-ai/insrc/pull/55094)."
      )


def _assert_no_parallel_universe_lock_conflicts(
  bt_proto: behavior_tree_pb2.BehaviorTree,
) -> None:
  """Verifies no bt.Parallel node pairs lock_the_universe skills with robot motion."""
  universe_locking_skills = {"ai.intrinsic.update_world"}
  motion_skills = {
    "ai.intrinsic.move_robot",
    "ai.intrinsic.move_to_contact",
    "ai.intrinsic.execute_geometric_trajectory",
  }

  for node in _iter_tree_nodes(bt_proto.root):
    if not node.HasField("parallel"):
      continue
    branch_skill_sets: list[set[str]] = []
    for child in node.parallel.children:
      branch_skills = {
        descendant.task.call_behavior.skill_id
        for descendant in _iter_tree_nodes(child)
        if descendant.HasField("task")
        and descendant.task.HasField("call_behavior")
      }
      branch_skill_sets.append(branch_skills)

    for i, skills_a in enumerate(branch_skill_sets):
      for j, skills_b in enumerate(branch_skill_sets):
        if i == j:
          continue
        if (skills_a & universe_locking_skills) and (skills_b & motion_skills):
          raise AssertionError(
            f"Executive StatusCode 18201 conflict in Parallel node '{node.name}': "
            f"branch {i} executes {skills_a & universe_locking_skills} "
            "(lock_the_universe: true) concurrently with branch "
            f"{j} executing {skills_b & motion_skills}."
          )


class HermeticSolutionAndBehaviorTreeContractTest(absltest.TestCase):
  """Tier 1 + Tier 2 hermetic validation of tree.proto, solution skills, and feature flags."""

  @classmethod
  def setUpClass(cls) -> None:
    super().setUpClass()
    cls.skill_infos = _load_real_skill_infos()
    build_path = _find_runfile("_main/BUILD")
    with open(build_path, encoding="utf-8") as f:
      cls.build_content = f.read()
    cls.cell_world_objects = _parse_build_solution_instances(cls.build_content)
    cls.global_values_content = '    "enable_python_task_node" true\n'

  def _build_real_tree_for_config(
    self,
    config_path: str,
    use_dio_gripper: bool = False,
    num_cycles_override: int | None = 1,
    motion_planner: MotionPlannerType = MotionPlannerType.INTRINSIC,
  ) -> tuple[bt.BehaviorTree, behavior_tree_pb2.BehaviorTree]:
    config = load_app_config(config_path)
    cell_key = "lab_bb_01" if "lab_bb_01" in config_path else "omts"
    world_objects = self.cell_world_objects[cell_key]
    solution = FakeSolution(self.skill_infos, world_objects=world_objects)
    motion_backend = create_motion_backend(
      planner_type=motion_planner,
      solution=solution,
      robot_config=config.robot,
      motion_config=config.motion,
    )
    robot = Robot(
      solution=solution,
      config=config.robot,
      motion_backend=motion_backend,
    )
    if use_dio_gripper:
      dio_gripper_cfg = dataclasses.replace(
        config.gripper,
        dio_open_pin=0,
        dio_close_pin=1,
        dio_output_block_name="digital_out",
        dio_device_name="ur_module",
      )
      gripper: GripperInterface = DioGripper(
        solution=solution, config=dio_gripper_cfg
      )
    else:
      gripper = RobotiqGripper(solution=solution, config=config.gripper)
    machine = (
      DioCncMachine(solution=solution, config=config.machine)
      if config.machine is not None
      else None
    )
    vision = OrbbecVision(solution=solution, config=config.vision)
    infeed_strategy = PerceptionInfeedStrategy(
      config=config.vision,
      view_frame_name=config.frames.view_frame,
    )
    tree = build_machine_tending_behavior_tree(
      robot=robot,
      gripper=gripper,
      machine=machine,
      vision=vision,
      infeed_strategy=infeed_strategy,
      config=config,
      num_cycles_override=num_cycles_override,
      tree_name=f"Hermetic Tree ({config_path})",
    )
    tree.validate_id_uniqueness()
    tree._validate_signatures()
    return tree, tree.proto

  def _assert_tier1_tree_proto(
    self,
    config_path: str,
    use_dio: bool,
    num_cycles: int,
    motion_planner: MotionPlannerType,
  ) -> None:
    _, bt_proto = self._build_real_tree_for_config(
      config_path,
      use_dio_gripper=use_dio,
      num_cycles_override=num_cycles,
      motion_planner=motion_planner,
    )
    all_nodes = _iter_tree_nodes(bt_proto.root)
    self.assertNotEmpty(all_nodes)
    if num_cycles != 1:
      self.assertTrue(bt_proto.root.HasField("loop"))

    # Verify OrbbecVision._create_frame_calc_script_task generated a real
    # FileDescriptorSet, packed parameters Any, and CEL blackboard assignments.
    calc_nodes = [
      n
      for n in all_nodes
      if n.HasField("task")
      and n.task.HasField("execute_code")
      and "Calculate & Update Dynamic Grasp" in n.name
    ]
    self.assertLen(calc_nodes, 1)
    exec_code = calc_nodes[0].task.execute_code
    self.assertNotEmpty(exec_code.parameter_message_full_name)
    self.assertNotEmpty(exec_code.file_descriptor_set.file)

    params_msg = skill_utils.create_message_from_file_descriptor_set(
      exec_code.file_descriptor_set,
      exec_code.parameter_message_full_name,
    )
    self.assertTrue(exec_code.parameters.proto.Unpack(params_msg))
    expected_offset_z = load_app_config(config_path).cycle.approach_offset_z
    self.assertAlmostEqual(
      params_msg.approach_offset_z, expected_offset_z, places=5
    )
    self.assertEqual(params_msg.parent_object, "root")
    self.assertEqual(params_msg.pregrasp_frame_name, "pre_grasp")
    self.assertEqual(params_msg.grasp_frame_name, "grasp")
    self.assertEqual(params_msg.camera_name, "orbbec_camera")
    self.assertEqual(params_msg.tool_object_name, "gripper")
    self.assertEqual(params_msg.tool_frame_name, "tool_frame")

    assignment_map = {
      a.path: a.cel_expression for a in exec_code.parameters.assign
    }
    for pose_field in (
      "pos_x",
      "pos_y",
      "pos_z",
      "ori_x",
      "ori_y",
      "ori_z",
      "ori_w",
    ):
      self.assertIn(pose_field, assignment_map)
      self.assertIn("estimates[0].root_t_target.", assignment_map[pose_field])

  def test_tier1_omts_and_lab_bb_01_tree_proto_serialization_and_descriptors(
    self,
  ) -> None:
    expected_skills = {
      "ai.intrinsic.move_robot",
      "ai.intrinsic.move_to_contact",
      "ai.intrinsic.control_pinch_gripper",
      "ai.intrinsic.enable_gripper",
      "ai.intrinsic.attach_object_to_robot",
      "ai.intrinsic.detach_object",
      "ai.intrinsic.dio_set_output",
      "ai.intrinsic.dio_read_input",
      "ai.intrinsic.update_world",
      "ai.intrinsic.gripper_cmd_skill",
      "ai.intrinsic.capture_images",
      "ai.intrinsic.estimate_pose_multi_view",
      "ai.intrinsic.execute_geometric_trajectory",
    }
    self.assertTrue(expected_skills.issubset(set(self.skill_infos.keys())))

    cases = [
      (
        "configs/omts/app_config.yaml",
        False,
        1,
        MotionPlannerType.INTRINSIC,
      ),
      (
        "configs/omts/app_config.yaml",
        True,
        2,
        MotionPlannerType.INTRINSIC,
      ),
      (
        "configs/lab_bb_01/app_config.yaml",
        False,
        0,
        MotionPlannerType.INTRINSIC,
      ),
    ]

    for config_path, use_dio, num_cycles, motion_planner in cases:
      with self.subTest(
        config_path=config_path,
        use_dio=use_dio,
        num_cycles=num_cycles,
        motion_planner=motion_planner.value,
      ):
        self._assert_tier1_tree_proto(
          config_path, use_dio, num_cycles, motion_planner
        )

  def test_tier1_proto_builder_handles_field_metadata_options_and_maps(
    self,
  ) -> None:
    builder = pb.ProtoBuilder(stub=FakeProtoBuilderStub())
    sig = builder.create_signature_with_args(
      parameters=pb.MessageSpec(
        fields=[
          pb.FieldSpec(
            type="float",
            name="offset_m",
            number=1,
            unit="m",
            arg=0.05,
          ),
          pb.MapFieldSpec(
            key_type="string",
            value_type="int32",
            name="pin_map",
            number=2,
            arg={"open": 0, "close": 1},
          ),
          pb.FieldSpec(
            type="string",
            name="tail_field",
            number=3,
            arg="still_present",
          ),
        ]
      )
    )
    self.assertIsNotNone(sig.params_message)
    assert sig.params_message is not None
    self.assertAlmostEqual(sig.params_message.offset_m, 0.05, places=5)
    self.assertEqual(dict(sig.params_message.pin_map), {"open": 0, "close": 1})
    self.assertEqual(sig.params_message.tail_field, "still_present")

  def test_tier2_platform_feature_flag_contract_catches_disabled_python_node(
    self,
  ) -> None:
    _, bt_proto = self._build_real_tree_for_config(
      "configs/omts/app_config.yaml"
    )
    _assert_platform_feature_flags_support_tree(
      bt_proto, self.global_values_content
    )

    broken_template = self.global_values_content.replace(
      '"enable_python_task_node" true',
      '"enable_python_task_node" false',
    )
    with self.assertRaisesRegex(
      AssertionError, "enable_python_task_node.*insrc/pull/55094"
    ):
      _assert_platform_feature_flags_support_tree(bt_proto, broken_template)

  def _assert_tier2_manifest_for_case(
    self,
    cell_key: str,
    config_path: str,
    motion_planner: MotionPlannerType,
  ) -> None:
    registered_skill_ids = set(self.skill_infos.keys())
    _, bt_proto = self._build_real_tree_for_config(
      config_path,
      motion_planner=motion_planner,
    )
    behavior_calls = [
      n.task.call_behavior
      for n in _iter_tree_nodes(bt_proto.root)
      if n.HasField("task") and n.task.HasField("call_behavior")
    ]
    self.assertNotEmpty(behavior_calls)

    invoked_skill_ids = {call.skill_id for call in behavior_calls}
    if motion_planner == MotionPlannerType.MOVEIT:
      self.assertIn("ai.intrinsic.moveit_plan_motion_skill", invoked_skill_ids)
      self.assertIn(
        "ai.intrinsic.execute_geometric_trajectory", invoked_skill_ids
      )
      self.assertNotIn("ai.intrinsic.move_robot", invoked_skill_ids)
    else:
      self.assertIn("ai.intrinsic.move_robot", invoked_skill_ids)

    for call in behavior_calls:
      self.assertIn(
        call.skill_id,
        registered_skill_ids,
        f"Skill '{call.skill_id}' invoked by BehaviorTree is missing "
        f"from omts_solution ({cell_key}, {motion_planner.value})!",
      )
      skill_info = self.skill_infos[call.skill_id]
      param_msg = skill_info.create_param_message()
      self.assertTrue(
        call.parameters.Unpack(param_msg),
        f"Failed to unpack BehaviorCall.parameters for skill "
        f"'{call.skill_id}' into "
        f"'{skill_info.parameter_message_full_name}'",
      )
      if call.skill_id == "ai.intrinsic.enable_gripper":
        self.assertEqual(param_msg.gripper.name, "schunk_egp_64nnb")
      param_fields = skill_info.parameter_descriptor().fields_by_name
      for assignment in call.assignments:
        root_field = assignment.parameter_path.split("[")[0].split(".")[0]
        self.assertIn(
          root_field,
          param_fields,
          f"Invalid parameter_path '{assignment.parameter_path}' on "
          f"'{skill_info.parameter_message_full_name}'",
        )
      if call.skill_id == "ai.intrinsic.execute_geometric_trajectory":
        path_assignments = [
          a for a in call.assignments if a.parameter_path == "path"
        ]
        self.assertLen(path_assignments, 1)
        self.assertTrue(
          path_assignments[0].cel_expression.endswith(".path"),
          f"Unexpected path CEL expression: "
          f"'{path_assignments[0].cel_expression}'",
        )

    if cell_key == "omts":
      self.assertIn("ai.intrinsic.enable_gripper", invoked_skill_ids)
    else:
      self.assertNotIn("ai.intrinsic.enable_gripper", invoked_skill_ids)

  def test_tier2_solution_manifest_skill_and_parameter_schema_completeness(
    self,
  ) -> None:
    omts_instances = set(self.cell_world_objects["omts"])
    lab_instances = set(self.cell_world_objects["lab_bb_01"])
    self.assertIn("cnc_enclosure", omts_instances)
    self.assertIn("schunk_egp_64nnb", omts_instances)
    self.assertNotIn("cnc_enclosure", lab_instances)
    self.assertNotIn("schunk_egp_64nnb", lab_instances)
    self.assertIn("moveit_planning_service", omts_instances)
    self.assertIn("moveit_planning_service", lab_instances)

    for cell_key, config_path in (
      ("omts", "configs/omts/app_config.yaml"),
      ("lab_bb_01", "configs/lab_bb_01/app_config.yaml"),
    ):
      with self.subTest(
        cell_key=cell_key, motion_planner=MotionPlannerType.INTRINSIC.value
      ):
        self._assert_tier2_manifest_for_case(
          cell_key, config_path, MotionPlannerType.INTRINSIC
        )

  def _assert_tier2_concurrency_for_planner(
    self, motion_planner: MotionPlannerType
  ) -> None:
    for config_path in (
      "configs/omts/app_config.yaml",
      "configs/lab_bb_01/app_config.yaml",
    ):
      with self.subTest(
        config_path=config_path, motion_planner=motion_planner.value
      ):
        _, bt_proto = self._build_real_tree_for_config(
          config_path,
          motion_planner=motion_planner,
        )
        _assert_no_parallel_universe_lock_conflicts(bt_proto)

    config = load_app_config("configs/omts/app_config.yaml")
    solution = FakeSolution(
      self.skill_infos,
      world_objects=self.cell_world_objects["omts"],
    )
    motion_backend = create_motion_backend(
      planner_type=motion_planner,
      solution=solution,
      robot_config=config.robot,
      motion_config=config.motion,
    )
    robot = Robot(
      solution=solution,
      config=config.robot,
      motion_backend=motion_backend,
    )
    assert config.machine is not None
    machine = DioCncMachine(solution=solution, config=config.machine)
    illegal_parallel_tree = bt.BehaviorTree(
      name=f"Illegal Parallel Tree ({motion_planner.value})",
      root=bt.Parallel(
        name="Concurrent Door & Motion",
        children=[
          machine.build_open_door_task(),
          robot.build_move_joint_task("home"),
        ],
      ),
    )
    with self.assertRaisesRegex(
      AssertionError, "Executive StatusCode 18201 conflict"
    ):
      _assert_no_parallel_universe_lock_conflicts(illegal_parallel_tree.proto)

  def test_tier2_executive_concurrency_contract_catches_status_18201(
    self,
  ) -> None:
    self._assert_tier2_concurrency_for_planner(MotionPlannerType.INTRINSIC)

  def test_tier1_and_tier2_moveit_motion_planner_contracts(self) -> None:
    if "ai.intrinsic.moveit_plan_motion_skill" not in self.skill_infos:
      self.skipTest(
        "ai.intrinsic.moveit_plan_motion_skill not bundled in v0.1.0 release"
      )
    for cell_key, config_path in (
      ("omts", "configs/omts/app_config.yaml"),
      ("lab_bb_01", "configs/lab_bb_01/app_config.yaml"),
    ):
      with self.subTest(stage="tier1", cell_key=cell_key):
        self._assert_tier1_tree_proto(
          config_path, False, 1, MotionPlannerType.MOVEIT
        )
      with self.subTest(stage="tier2_manifest", cell_key=cell_key):
        self._assert_tier2_manifest_for_case(
          cell_key, config_path, MotionPlannerType.MOVEIT
        )
    self._assert_tier2_concurrency_for_planner(MotionPlannerType.MOVEIT)


if __name__ == "__main__":
  absltest.main()
