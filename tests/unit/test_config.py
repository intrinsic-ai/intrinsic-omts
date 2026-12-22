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

"""Unit tests for strict cell YAML configuration loading."""

import dataclasses
import pathlib
import tempfile
from unittest import mock

import yaml
from absl import app
from absl.testing import absltest
from intrinsic.solutions import execution

from src import main as omts_main
from src.core.config import (
  AppConfig,
  GraspConfig,
  GripperConfig,
  MotionConfig,
  load_app_config,
  load_gripper_jaws,
  with_workpiece,
)
from src.core.types import GraspPlannerType, MotionPlannerType, SimulationMode
from src.hardware.grasp_planners import create_grasp_planner
from src.hardware.grasping import GraspPlannerInterface
from src.hardware.motion_backend import (
  DefaultMotionBackend,
  MotionBackendInterface,
)
from src.hardware.motion_backends import create_motion_backend


class ConfigTest(absltest.TestCase):
  def test_load_omts_app_config(self):
    config = load_app_config("configs/omts/app_config.yaml")
    self.assertIsInstance(config, AppConfig)
    self.assertEqual(config.cell_name, "omts")
    self.assertEqual(config.robot.arm_part_name, "ur_module")
    self.assertEqual(config.robot.enclosure_object_name, "enclosure")
    self.assertEqual(config.gripper.type, "robotiq")
    self.assertEqual(
      config.gripper.joint_name, "robotiq_hande_left_finger_joint"
    )
    self.assertIsNone(config.gripper.action_name)
    self.assertIsNone(config.gripper.dio_open_pin)
    self.assertIsNone(config.gripper.dio_close_pin)
    self.assertIsNone(config.gripper.dio_device_name)
    self.assertIsNone(config.gripper.dio_output_block_name)
    self.assertEqual(config.machine.enclosure_object_name, "cnc_enclosure")
    self.assertEqual(config.machine.vise_object_name, "schunk_egp_64nnb")
    self.assertEqual(config.machine.output_block_name, "standard_out")
    self.assertEqual(config.machine.input_block_name, "standard_in")
    self.assertEqual(config.frames.transit_frame, "transit")
    self.assertEqual(config.frames.preplace_vise_frame, "vise_pre_place")
    self.assertEqual(config.frames.place_vise_frame, "vise_place")
    self.assertEqual(
      config.vision.perception_service_name, "nvidia_pose_estimator_service"
    )
    self.assertEqual(
      config.vision.pose_estimator_id,
      "ai.intrinsic.raw_stock_2x3x5_estimator_text",
    )
    self.assertEqual(config.vision.sensor_ids, (1, 4))
    self.assertFalse(config.vision.pose_in_root_frame)
    self.assertEqual(config.cycle.workpiece_id, "raw_stock_2x3x5")

  def test_load_touchdown_combines_standoff_and_retract(self):
    config = load_app_config("configs/omts/app_config.yaml")
    touchdown = config.load_touchdown
    self.assertAlmostEqual(
      touchdown.standoff_m,
      config.cycle.standoff_distance_meters
      + config.cycle.retract_distance_meters,
    )
    self.assertEqual(touchdown.force_n, config.cycle.load_seat_force_newtons)
    self.assertEqual(
      touchdown.timeout_s, config.cycle.touchdown_timeout_seconds
    )
    self.assertEqual(touchdown.retract_after_m, 0.0)

  def test_vision_pose_in_root_frame_override(self):
    raw = yaml.safe_load(
      pathlib.Path("configs/omts/app_config.yaml").read_text(encoding="utf-8")
    )
    raw["vision"]["pose_in_root_frame"] = True
    with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False) as tmp:
      yaml.safe_dump(raw, tmp)
      tmp_path = tmp.name

    config = load_app_config(tmp_path)
    self.assertTrue(config.vision.pose_in_root_frame)

  def test_load_lab_bb_01_app_config(self):
    config = load_app_config("configs/lab_bb_01/app_config.yaml")
    self.assertIsInstance(config, AppConfig)
    self.assertEqual(config.cell_name, "lab_bb_01")
    self.assertEqual(config.gripper.type, "robotiq")
    self.assertIsNone(config.gripper.dio_output_block_name)
    self.assertIsNone(config.machine)
    self.assertIsNone(config.frames.transit_frame)
    self.assertEqual(config.robot.enclosure_object_name, "enclosure")
    self.assertEqual(config.grasp.planner_type, GraspPlannerType.CUBOID_CENTER)
    self.assertEqual(config.grasp.moveit_surfaces, (0, 1, 4, 5))

  def test_omitted_grasp_section_defaults_to_cuboid_center(self):
    raw = yaml.safe_load(
      pathlib.Path("configs/omts/app_config.yaml").read_text(encoding="utf-8")
    )
    del raw["grasp"]
    with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False) as tmp:
      yaml.safe_dump(raw, tmp)
      tmp_path = tmp.name

    config = load_app_config(tmp_path)
    self.assertEqual(config.grasp.planner_type, GraspPlannerType.CUBOID_CENTER)

  def test_grasp_section_selects_moveit(self):
    raw = yaml.safe_load(
      pathlib.Path("configs/omts/app_config.yaml").read_text(encoding="utf-8")
    )
    raw["grasp"]["planner"] = "moveit"
    raw["grasp"]["moveit_surfaces"] = [4]
    with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False) as tmp:
      yaml.safe_dump(raw, tmp)
      tmp_path = tmp.name

    config = load_app_config(tmp_path)
    self.assertEqual(config.grasp.planner_type, GraspPlannerType.MOVEIT)
    self.assertEqual(config.grasp.moveit_surfaces, (4,))

  def test_unsupported_grasp_planner_fails_loudly(self):
    raw = yaml.safe_load(
      pathlib.Path("configs/omts/app_config.yaml").read_text(encoding="utf-8")
    )
    raw["grasp"] = {"planner": "nonexistent_planner"}
    with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False) as tmp:
      yaml.safe_dump(raw, tmp)
      tmp_path = tmp.name

    with self.assertRaisesRegex(
      ValueError, "Unsupported grasp planner 'nonexistent_planner'"
    ):
      load_app_config(tmp_path)

  def test_mesh_planner_gripper_comes_from_the_catalogue(self):
    config = load_app_config("configs/omts/app_config.yaml")
    self.assertEqual(
      config.grasp.antipodal_mesh_jaws, load_gripper_jaws("robotiq_hande")
    )

  def test_unknown_mesh_planner_gripper_fails_loudly(self):
    raw = yaml.safe_load(
      pathlib.Path("configs/omts/app_config.yaml").read_text(encoding="utf-8")
    )
    raw["grasp"]["antipodal_mesh_gripper"] = "hande"
    with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False) as tmp:
      yaml.safe_dump(raw, tmp)
      tmp_path = tmp.name

    with self.assertRaisesRegex(KeyError, "Unknown gripper 'hande'"):
      load_app_config(tmp_path)

  def test_jaws_cannot_be_set_directly(self):
    raw = yaml.safe_load(
      pathlib.Path("configs/omts/app_config.yaml").read_text(encoding="utf-8")
    )
    raw["grasp"]["antipodal_mesh_jaws"] = {"min_width_m": 0.01}
    with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False) as tmp:
      yaml.safe_dump(raw, tmp)
      tmp_path = tmp.name

    with self.assertRaisesRegex(ValueError, "antipodal_mesh_gripper"):
      load_app_config(tmp_path)

  def test_missing_required_section_fails_loudly(self):
    yaml_content = """
cell_name: "incomplete_cell"
robot:
  arm_part_name: "ur_module"
  tool_object_name: "gripper"
  tool_frame_name: "tool_frame"
"""
    with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False) as tmp:
      tmp.write(yaml_content)
      tmp_path = tmp.name

    with self.assertRaisesRegex(
      KeyError, "Missing required configuration section 'gripper'"
    ):
      load_app_config(tmp_path)

  def test_missing_required_field_fails_loudly(self):
    yaml_content = """
cell_name: "incomplete_cell"
robot:
  arm_part_name: "ur_module"
  tool_object_name: "gripper"
"""
    with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False) as tmp:
      tmp.write(yaml_content)
      tmp_path = tmp.name

    with self.assertRaisesRegex(
      KeyError, "Missing required configuration field.*tool_frame_name"
    ):
      load_app_config(tmp_path)

  def test_missing_robotiq_gripper_field_fails_loudly(self):
    yaml_content = """
cell_name: "incomplete_cell"
robot:
  arm_part_name: "ur_module"
  tool_object_name: "gripper"
  tool_frame_name: "tool_frame"
gripper:
  type: "robotiq"
  joint_name: "robotiq_hande_left_finger_joint"
  open_position: 0.025
"""
    with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False) as tmp:
      tmp.write(yaml_content)
      tmp_path = tmp.name

    with self.assertRaisesRegex(
      KeyError, "Missing required configuration field.*close_position"
    ):
      load_app_config(tmp_path)

  def test_missing_dio_gripper_fields_and_invalid_yaml_root(self):
    with self.assertRaisesRegex(
      KeyError, "Missing required configuration field.*dio_output_block_name"
    ):
      GripperConfig(type="dio", dio_open_pin=0, dio_close_pin=1)

    with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False) as tmp:
      tmp.write("- not_a_mapping\n")
      list_path = tmp.name
    with self.assertRaisesRegex(ValueError, "must contain a top-level mapping"):
      load_app_config(list_path)

    with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False) as tmp:
      tmp.write("robot:\n  arm_part_name: ur_module\n")
      no_cell_path = tmp.name
    with self.assertRaisesRegex(KeyError, "Missing required field 'cell_name'"):
      load_app_config(no_cell_path)

  @mock.patch("src.main.deployments.connect")
  @mock.patch("src.main.build_machine_tending_behavior_tree")
  def test_run_machine_tending_pipeline_omts_and_dio_and_errors(
    self, mock_build_bt: mock.MagicMock, mock_connect: mock.MagicMock
  ):
    mock_solution = mock.MagicMock()
    mock_solution.resources = {
      "orbbec_camera": mock.MagicMock(),
      "nvidia_pose_estimator_service": mock.MagicMock(),
    }
    mock_connect.return_value = mock_solution
    mock_tree = mock.MagicMock()
    mock_build_bt.return_value = mock_tree

    omts_cfg = load_app_config("configs/omts/app_config.yaml")
    omts_main.run_machine_tending_pipeline(
      solution_address="localhost:17080",
      config=omts_cfg,
      simulation_mode=SimulationMode.PREVIEW,
      num_cycles_override=2,
    )
    mock_solution.executive.run.assert_called_once_with(
      mock_tree,
      simulation_mode=execution.Executive.SimulationMode.PREVIEW,
    )

    # Test with DIO gripper and lab_bb_01 (no CNC machine)
    lab_cfg = load_app_config("configs/lab_bb_01/app_config.yaml")
    dio_cfg = dataclasses.replace(
      lab_cfg,
      gripper=GripperConfig(
        type="dio",
        dio_open_pin=0,
        dio_close_pin=1,
        dio_device_name="ur_module",
        dio_output_block_name="standard_out",
      ),
    )
    mock_solution.executive.run.reset_mock()
    omts_main.run_machine_tending_pipeline(
      solution_address="localhost:17080",
      config=dio_cfg,
    )
    self.assertIsNone(mock_build_bt.call_args.kwargs["machine"])
    mock_solution.executive.run.assert_called_once_with(
      mock_tree, simulation_mode=None
    )

    # Unsupported infeed_mode raises ValueError
    grid_cfg = dataclasses.replace(
      lab_cfg,
      vision=dataclasses.replace(lab_cfg.vision, infeed_mode="grid"),
    )
    with self.assertRaisesRegex(ValueError, "Unsupported infeed_mode 'grid'"):
      omts_main.run_machine_tending_pipeline(
        solution_address="localhost:17080",
        config=grid_cfg,
      )

    # Extra CLI positional argument raises UsageError
    with self.assertRaises(app.UsageError):
      omts_main.main(["main.py", "unexpected_arg"])


class GraspConfigTest(absltest.TestCase):
  """Unit tests for the grasp planner selection dataclass."""

  def test_defaults_to_cuboid_center(self):
    self.assertEqual(GraspConfig().planner_type, GraspPlannerType.CUBOID_CENTER)

  def test_planner_type_returns_the_matching_enum_member(self):
    config = GraspConfig(planner="cuboid_center")
    self.assertIs(config.planner_type, GraspPlannerType.CUBOID_CENTER)

  def test_rejects_an_unknown_planner(self):
    with self.assertRaises(ValueError):
      GraspConfig(planner="nonexistent_planner")

  def test_error_names_the_section_and_the_supported_values(self):
    with self.assertRaises(ValueError) as ctx:
      GraspConfig(planner="Cuboid_Center")
    message = str(ctx.exception)
    self.assertIn("'grasp'", message)
    self.assertIn("cuboid_center", message)

  def test_is_immutable(self):
    config = GraspConfig()
    with self.assertRaises(dataclasses.FrozenInstanceError):
      config.planner = "something_else"

  def test_empty_moveit_surfaces_means_every_surface(self):
    self.assertEqual(GraspConfig().moveit_surfaces, ())

  def test_rejects_out_of_range_moveit_surface(self):
    with self.assertRaisesRegex(ValueError, "moveit_surfaces"):
      GraspConfig(moveit_surfaces=(0, 6))

  def test_rejects_non_positive_moveit_numeric_fields(self):
    with self.assertRaisesRegex(ValueError, "moveit_num_rotations"):
      GraspConfig(moveit_num_rotations=0)
    with self.assertRaisesRegex(ValueError, "moveit_retract_dist_m"):
      GraspConfig(moveit_retract_dist_m=0.0)
    with self.assertRaisesRegex(ValueError, "moveit_timeout_ms"):
      GraspConfig(moveit_timeout_ms=-1.0)

  def test_rejects_negative_settle_but_allows_zero(self):
    with self.assertRaisesRegex(ValueError, "moveit_settle_seconds"):
      GraspConfig(moveit_settle_seconds=-0.1)
    self.assertEqual(
      GraspConfig(moveit_settle_seconds=0.0).moveit_settle_seconds, 0.0
    )

  def test_rejects_a_negative_contact_edge_margin(self):
    with self.assertRaisesRegex(ValueError, "contact_edge_margin_m"):
      GraspConfig(antipodal_mesh_contact_edge_margin_m=-0.001)


class GraspPlannerFactoryTest(absltest.TestCase):
  """Unit tests for `create_grasp_planner`."""

  def test_cuboid_center_needs_no_planner_object(self):
    """Its frames come from the perception pipeline, not from a planner."""
    planner = create_grasp_planner(
      planner_type=GraspPlannerType.CUBOID_CENTER,
      solution=mock.MagicMock(),
      config=GraspConfig(),
      tool_object_name="gripper",
    )
    self.assertIsNone(planner)

  def test_moveit_forwards_configuration(self):
    config = GraspConfig(
      planner=GraspPlannerType.MOVEIT.value,
      moveit_surfaces=(4,),
      moveit_num_rotations=8,
      moveit_settle_seconds=1.5,
    )

    planner = create_grasp_planner(
      planner_type=GraspPlannerType.MOVEIT,
      solution=mock.MagicMock(),
      config=config,
      tool_object_name="gripper",
    )

    self.assertIsInstance(planner, GraspPlannerInterface)
    self.assertEqual(planner.default_surfaces, (4,))
    self.assertEqual(planner.default_num_rotations, 8)
    self.assertEqual(planner.default_settle_seconds, 1.5)

  def test_cell_configs_name_a_mesh_planner_gripper(self):
    """The README demo selects the mesh planner on these configs by flag."""
    for path in (
      "configs/omts/app_config.yaml",
      "configs/lab_bb_01/app_config.yaml",
    ):
      with self.subTest(path=path):
        planner = create_grasp_planner(
          planner_type=GraspPlannerType.ANTIPODAL_MESH,
          solution=mock.MagicMock(),
          config=load_app_config(path).grasp,
          tool_object_name="gripper",
          robot_object_name="ur_module",
        )
        self.assertIsInstance(planner, GraspPlannerInterface)

  def test_moveit_without_its_skill_fails_loudly(self):
    """Fails at startup, not mid-cycle, if the solution lacks the skill."""
    solution = mock.MagicMock()
    del solution.skills.ai.intrinsic.moveit_plan_grasp_skill

    with self.assertRaisesRegex(ValueError, "moveit_plan_grasp_skill"):
      create_grasp_planner(
        planner_type=GraspPlannerType.MOVEIT,
        solution=solution,
        config=GraspConfig(planner=GraspPlannerType.MOVEIT.value),
        tool_object_name="gripper",
      )

  def test_unhandled_backend_fails_loudly(self):
    """Guards against adding an enum member without a factory branch."""
    with self.assertRaisesRegex(ValueError, "Unhandled grasp planner"):
      create_grasp_planner(
        planner_type=mock.sentinel.future_planner,
        solution=mock.MagicMock(),
        config=GraspConfig(),
        tool_object_name="gripper",
      )


class WithWorkpieceTest(absltest.TestCase):
  def test_names_the_workpiece_and_its_estimator(self):
    lab = load_app_config("configs/lab_bb_01/app_config.yaml")
    banana = with_workpiece(lab, "banana")
    self.assertEqual(banana.cycle.workpiece_id, "banana")
    self.assertEqual(banana.vision.scene_object_id, "ai.intrinsic.banana")
    self.assertEqual(
      banana.vision.pose_estimator_id, "ai.intrinsic.banana_estimator_text"
    )
    self.assertEqual(banana.frames, lab.frames)

  def test_shipped_raw_stock_follows_the_naming(self):
    lab = load_app_config("configs/lab_bb_01/app_config.yaml")
    self.assertEqual(with_workpiece(lab, "raw_stock_2x3x5"), lab)


class GraspPlannerSelectionTest(absltest.TestCase):
  """Tests how the entry point resolves which grasp planner to use."""

  def _run_pipeline(self, mock_build_bt, mock_connect, **kwargs):
    mock_solution = mock.MagicMock()
    mock_solution.resources = {
      "orbbec_camera": mock.MagicMock(),
      "nvidia_pose_estimator_service": mock.MagicMock(),
    }
    mock_connect.return_value = mock_solution
    mock_build_bt.return_value = mock.MagicMock()
    config = load_app_config("configs/omts/app_config.yaml")
    omts_main.run_machine_tending_pipeline(
      solution_address="localhost:17080",
      config=config,
      **kwargs,
    )
    return mock_build_bt.call_args.kwargs

  @mock.patch("src.main.deployments.connect")
  @mock.patch("src.main.build_machine_tending_behavior_tree")
  def test_cuboid_center_passes_no_planner_to_the_tree(
    self, mock_build_bt: mock.MagicMock, mock_connect: mock.MagicMock
  ):
    kwargs = self._run_pipeline(mock_build_bt, mock_connect)
    self.assertIsNone(kwargs["grasp_planner"])

  @mock.patch("src.main.deployments.connect")
  @mock.patch("src.main.build_machine_tending_behavior_tree")
  def test_cli_override_is_accepted(
    self, mock_build_bt: mock.MagicMock, mock_connect: mock.MagicMock
  ):
    """The override path must work even when it names the current default."""
    kwargs = self._run_pipeline(
      mock_build_bt,
      mock_connect,
      grasp_planner_override=GraspPlannerType.CUBOID_CENTER,
    )
    self.assertIsNone(kwargs["grasp_planner"])

  @mock.patch("src.main.create_grasp_planner")
  @mock.patch("src.main.deployments.connect")
  @mock.patch("src.main.build_machine_tending_behavior_tree")
  def test_cli_override_takes_precedence_over_config(
    self,
    mock_build_bt: mock.MagicMock,
    mock_connect: mock.MagicMock,
    mock_factory: mock.MagicMock,
  ):
    """The shipped config says cuboid_center, so MOVEIT can only be the flag."""
    planner = mock.MagicMock()
    mock_factory.return_value = planner

    kwargs = self._run_pipeline(
      mock_build_bt,
      mock_connect,
      grasp_planner_override=GraspPlannerType.MOVEIT,
    )

    factory_kwargs = mock_factory.call_args.kwargs
    self.assertIs(factory_kwargs["planner_type"], GraspPlannerType.MOVEIT)
    self.assertEqual(factory_kwargs["tool_object_name"], "gripper")
    self.assertIs(kwargs["grasp_planner"], planner)

  @mock.patch("src.main.create_grasp_planner")
  @mock.patch("src.main.deployments.connect")
  @mock.patch("src.main.build_machine_tending_behavior_tree")
  def test_config_is_used_when_no_override_is_given(
    self,
    mock_build_bt: mock.MagicMock,
    mock_connect: mock.MagicMock,
    mock_factory: mock.MagicMock,
  ):
    mock_factory.return_value = None

    self._run_pipeline(mock_build_bt, mock_connect)

    self.assertIs(
      mock_factory.call_args.kwargs["planner_type"],
      GraspPlannerType.CUBOID_CENTER,
    )


class MotionConfigTest(absltest.TestCase):
  """Unit tests for the `MotionConfig` dataclass and YAML loading."""

  def test_defaults_to_intrinsic(self) -> None:
    config = MotionConfig()
    self.assertEqual(config.planner_type, MotionPlannerType.INTRINSIC)
    self.assertEqual(config.moveit_retry_attempts, 2)
    self.assertAlmostEqual(config.blending_radius_rad, 0.05)
    self.assertTrue(config.enable_collision_validation)
    self.assertEqual(config.moveit_settle_seconds, 0.0)

  def test_omitted_motion_section_defaults_to_intrinsic(self) -> None:
    raw = yaml.safe_load(
      pathlib.Path("configs/omts/app_config.yaml").read_text(encoding="utf-8")
    )
    raw.pop("motion", None)
    with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False) as tmp:
      yaml.safe_dump(raw, tmp)
      tmp_path = tmp.name

    config = load_app_config(tmp_path)
    self.assertEqual(config.motion.planner_type, MotionPlannerType.INTRINSIC)

  def test_shipped_cell_configs_default_to_intrinsic(self) -> None:
    for path in (
      "configs/omts/app_config.yaml",
      "configs/lab_bb_01/app_config.yaml",
    ):
      with self.subTest(path=path):
        config = load_app_config(path)
        self.assertEqual(
          config.motion.planner_type, MotionPlannerType.INTRINSIC
        )
        self.assertEqual(config.motion.moveit_group_name, "ur_manipulator")
        self.assertEqual(config.motion.moveit_tool_frame_name, "hande_tcp")

  def test_rejects_invalid_planner_and_unsafe_blending(self) -> None:
    with self.assertRaisesRegex(ValueError, "section 'motion'"):
      MotionConfig(planner="unknown")
    with self.assertRaisesRegex(ValueError, "moveit_retry_attempts"):
      MotionConfig(moveit_retry_attempts=0)
    with self.assertRaisesRegex(ValueError, "enable_collision_validation"):
      MotionConfig(
        blending_radius_rad=0.05,
        enable_collision_validation=False,
      )
    # Validation must remain enabled even when blending is 0.0 (64 mm spacer).
    with self.assertRaisesRegex(ValueError, "enable_collision_validation"):
      MotionConfig(
        blending_radius_rad=0.0,
        enable_collision_validation=False,
      )
    cfg = MotionConfig(
      blending_radius_rad=0.0,
      enable_collision_validation=True,
    )
    self.assertEqual(cfg.blending_radius_rad, 0.0)

  def test_validates_all_field_bounds(self) -> None:
    with self.assertRaisesRegex(ValueError, "moveit_group_name"):
      MotionConfig(moveit_group_name="")
    with self.assertRaisesRegex(ValueError, "moveit_group_name"):
      MotionConfig(moveit_group_name="   ")
    with self.assertRaisesRegex(ValueError, "moveit_tool_frame_name"):
      MotionConfig(moveit_tool_frame_name="")
    with self.assertRaisesRegex(ValueError, "moveit_tool_frame_name"):
      MotionConfig(moveit_tool_frame_name="  ")
    with self.assertRaisesRegex(ValueError, "moveit_timeout_ms"):
      MotionConfig(moveit_timeout_ms=0.0)
    with self.assertRaisesRegex(ValueError, "moveit_timeout_ms"):
      MotionConfig(moveit_timeout_ms=-5.0)
    with self.assertRaisesRegex(ValueError, "blending_radius_rad"):
      MotionConfig(blending_radius_rad=-0.01)
    with self.assertRaisesRegex(ValueError, "moveit_settle_seconds"):
      MotionConfig(moveit_settle_seconds=-0.1)

    boundary_cfg = MotionConfig(
      moveit_retry_attempts=1,
      moveit_settle_seconds=0.0,
      blending_radius_rad=0.0,
    )
    self.assertEqual(boundary_cfg.moveit_retry_attempts, 1)
    self.assertEqual(boundary_cfg.moveit_settle_seconds, 0.0)
    self.assertEqual(boundary_cfg.blending_radius_rad, 0.0)


class MotionBackendFactoryTest(absltest.TestCase):
  """Unit tests for `create_motion_backend`."""

  def setUp(self) -> None:
    super().setUp()
    self.robot_cfg = load_app_config("configs/omts/app_config.yaml").robot

  def test_intrinsic_returns_default_backend(self) -> None:
    backend = create_motion_backend(
      planner_type=MotionPlannerType.INTRINSIC,
      solution=mock.MagicMock(),
      robot_config=self.robot_cfg,
      motion_config=MotionConfig(),
    )
    self.assertIsInstance(backend, DefaultMotionBackend)

  def test_moveit_returns_motion_backend_interface(self) -> None:
    backend = create_motion_backend(
      planner_type=MotionPlannerType.MOVEIT,
      solution=mock.MagicMock(),
      robot_config=self.robot_cfg,
      motion_config=MotionConfig(planner=MotionPlannerType.MOVEIT.value),
    )
    self.assertIsInstance(backend, MotionBackendInterface)

  def test_moveit_forwards_non_default_motion_config_fields(self) -> None:
    motion_cfg = MotionConfig(
      planner=MotionPlannerType.MOVEIT.value,
      moveit_group_name="custom_arm",
      moveit_tool_frame_name="custom_tcp",
      moveit_timeout_ms=9500.0,
      moveit_retry_attempts=4,
      blending_radius_rad=0.12,
      enable_collision_validation=True,
      moveit_settle_seconds=0.4,
    )
    backend = create_motion_backend(
      planner_type=MotionPlannerType.MOVEIT,
      solution=mock.MagicMock(),
      robot_config=self.robot_cfg,
      motion_config=motion_cfg,
    )
    self.assertEqual(backend._group_name, "custom_arm")
    self.assertEqual(backend._tool_frame_name, "custom_tcp")
    self.assertAlmostEqual(backend._timeout_ms, 9500.0)
    self.assertEqual(backend._retry_attempts, 4)
    self.assertAlmostEqual(backend._blending_radius_rad, 0.12)
    self.assertTrue(backend._enable_collision_validation)
    self.assertAlmostEqual(backend._settle_seconds, 0.4)

  def test_moveit_missing_skill_fails_loudly(self) -> None:
    solution = mock.MagicMock()
    del solution.skills.ai.intrinsic.moveit_plan_motion_skill
    with self.assertRaisesRegex(ValueError, "moveit_plan_motion_skill"):
      create_motion_backend(
        planner_type=MotionPlannerType.MOVEIT,
        solution=solution,
        robot_config=self.robot_cfg,
        motion_config=MotionConfig(planner=MotionPlannerType.MOVEIT.value),
      )

  def test_unhandled_backend_fails_loudly(self) -> None:
    with self.assertRaisesRegex(ValueError, "Unhandled motion planner"):
      create_motion_backend(
        planner_type=mock.sentinel.future_motion_planner,
        solution=mock.MagicMock(),
        robot_config=self.robot_cfg,
        motion_config=MotionConfig(),
      )


class MotionPlannerSelectionTest(absltest.TestCase):
  """Tests CLI override precedence for `--motion_planner` in `src/main.py`."""

  @mock.patch("src.main.create_motion_backend")
  @mock.patch("src.main.deployments.connect")
  @mock.patch("src.main.build_machine_tending_behavior_tree")
  def test_cli_override_takes_precedence_over_config(
    self,
    mock_build_bt: mock.MagicMock,
    mock_connect: mock.MagicMock,
    mock_factory: mock.MagicMock,
  ) -> None:
    mock_solution = mock.MagicMock()
    mock_solution.resources = {
      "orbbec_camera": mock.MagicMock(),
      "nvidia_pose_estimator_service": mock.MagicMock(),
    }
    mock_connect.return_value = mock_solution
    mock_build_bt.return_value = mock.MagicMock()
    custom_backend = mock.MagicMock(spec=MotionBackendInterface)
    mock_factory.return_value = custom_backend

    config = load_app_config("configs/omts/app_config.yaml")
    omts_main.run_machine_tending_pipeline(
      solution_address="localhost:17080",
      config=config,
      motion_planner_override=MotionPlannerType.MOVEIT,
    )

    self.assertIs(
      mock_factory.call_args.kwargs["planner_type"],
      MotionPlannerType.MOVEIT,
    )
    robot = mock_build_bt.call_args.kwargs["robot"]
    self.assertIs(robot._motion_backend, custom_backend)


if __name__ == "__main__":
  absltest.main()
