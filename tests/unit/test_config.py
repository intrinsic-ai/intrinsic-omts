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
  AntipodalMeshConfig,
  AppConfig,
  GraspConfig,
  GripperConfig,
  ReturnShiftConfig,
  load_app_config,
  load_gripper_jaws,
  with_workpiece,
)
from src.core.types import GraspPlannerType, SimulationMode
from src.hardware.grasp_planners import create_grasp_planner
from src.hardware.grasping import GraspPlannerInterface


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
    for cell in ("omts", "lab_bb_01"):
      with self.subTest(cell=cell):
        config = load_app_config(f"configs/{cell}/app_config.yaml")
        self.assertEqual(
          config.grasp.antipodal_mesh.jaws, load_gripper_jaws("robotiq_hande")
        )

  def test_unknown_mesh_planner_gripper_fails_loudly(self):
    raw = yaml.safe_load(
      pathlib.Path("configs/omts/app_config.yaml").read_text(encoding="utf-8")
    )
    raw["grasp"]["antipodal_mesh"]["gripper"] = "hande"
    with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False) as tmp:
      yaml.safe_dump(raw, tmp)
      tmp_path = tmp.name

    with self.assertRaisesRegex(KeyError, "Unknown gripper 'hande'"):
      load_app_config(tmp_path)

  def test_jaws_cannot_be_set_directly(self):
    raw = yaml.safe_load(
      pathlib.Path("configs/omts/app_config.yaml").read_text(encoding="utf-8")
    )
    with tempfile.TemporaryDirectory() as directory:
      path = pathlib.Path(directory) / "app_config.yaml"
      for jaws in ({"min_width_m": 0.01}, None):
        with self.subTest(jaws=jaws):
          raw["grasp"]["antipodal_mesh"]["jaws"] = jaws
          path.write_text(yaml.safe_dump(raw), encoding="utf-8")
          with self.assertRaisesRegex(
            ValueError,
            r"Set grasp\.antipodal_mesh\.gripper .* instead of "
            r"grasp\.antipodal_mesh\.jaws",
          ):
            load_app_config(path)

  def test_flat_antipodal_mesh_key_names_its_new_place(self):
    raw = yaml.safe_load(
      pathlib.Path("configs/omts/app_config.yaml").read_text(encoding="utf-8")
    )
    # The old jaw geometry now comes from the gripper catalogue, so it must
    # point at `gripper`, not at the rejected `antipodal_mesh.jaws`.
    for old_key, new_key in (
      ("antipodal_mesh_gripper", "gripper"),
      ("antipodal_mesh_jaws", "gripper"),
      ("antipodal_mesh_pregrasp_distance_m", "pregrasp_distance_m"),
      ("antipodal_mesh_max_approach_tilt_deg", "max_approach_tilt_deg"),
      ("antipodal_mesh_contact_edge_margin_m", "contact_edge_margin_m"),
      ("antipodal_mesh_collision_margin_m", "collision_margin_m"),
    ):
      with self.subTest(old_key=old_key):
        raw["grasp"] = {old_key: 1}
        with tempfile.TemporaryDirectory() as directory:
          path = pathlib.Path(directory) / "app_config.yaml"
          path.write_text(yaml.safe_dump(raw), encoding="utf-8")
          with self.assertRaisesRegex(
            ValueError,
            rf"grasp\.{old_key} .* moved to grasp\.antipodal_mesh\.{new_key}\.",
          ):
            load_app_config(path)

  def test_antipodal_mesh_must_be_a_mapping(self):
    raw = yaml.safe_load(
      pathlib.Path("configs/omts/app_config.yaml").read_text(encoding="utf-8")
    )
    with tempfile.TemporaryDirectory() as directory:
      path = pathlib.Path(directory) / "app_config.yaml"
      for mesh in (None, 3):
        with self.subTest(mesh=mesh):
          raw["grasp"]["antipodal_mesh"] = mesh
          path.write_text(yaml.safe_dump(raw), encoding="utf-8")
          with self.assertRaisesRegex(
            ValueError, r"grasp\.antipodal_mesh .* must be a mapping"
          ):
            load_app_config(path)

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

  def test_antipodal_mesh_defaults_to_no_gripper(self):
    self.assertIsNone(GraspConfig().antipodal_mesh.gripper)

  def test_rejects_non_finite_mesh_distances(self):
    for name in ("pregrasp_distance_m", "contact_edge_margin_m"):
      for value in (float("nan"), float("inf")):
        with (
          self.subTest(name=name, value=value),
          self.assertRaisesRegex(ValueError, name),
        ):
          AntipodalMeshConfig(**{name: value})

  def test_rejects_invalid_return_shift_tries(self):
    for max_tries in (0, -1, 2.0, True):
      with (
        self.subTest(max_tries=max_tries),
        self.assertRaisesRegex(ValueError, "max_tries"),
      ):
        ReturnShiftConfig(
          center_x=0.25,
          center_y=0.2,
          center_rz_degrees=180.0,
          bounds_x=0.1,
          bounds_y=0.1,
          max_tries=max_tries,
        )

  def test_rejects_a_negative_contact_edge_margin(self):
    with self.assertRaisesRegex(
      ValueError, r"grasp\.antipodal_mesh\.contact_edge_margin_m"
    ):
      AntipodalMeshConfig(contact_edge_margin_m=-0.001)

  def test_rejects_invalid_collision_margins(self):
    for margin in (-0.001, float("nan")):
      with (
        self.subTest(margin=margin),
        self.assertRaisesRegex(
          ValueError, r"grasp\.antipodal_mesh\.collision_margin_m"
        ),
      ):
        AntipodalMeshConfig(collision_margin_m=margin)

  def test_app_configs_list_every_mesh_setting(self):
    expected = {f.name for f in dataclasses.fields(AntipodalMeshConfig)}
    expected.remove("jaws")
    for path in (
      "configs/omts/app_config.yaml",
      "configs/lab_bb_01/app_config.yaml",
    ):
      with self.subTest(path=path):
        raw = yaml.safe_load(pathlib.Path(path).read_text())
        self.assertEqual(set(raw["grasp"]["antipodal_mesh"]), expected)

  def test_validates_search_settings_on_load(self):
    for name, value in (
      ("friction_cone_half_angle_deg", 95),
      ("num_samples", "many"),
    ):
      with (
        self.subTest(name=name),
        self.assertRaisesRegex(ValueError, rf"grasp\.antipodal_mesh\.{name}"),
      ):
        self._load_mesh_settings({name: value})
    config = self._load_mesh_settings({"num_samples": 500})
    self.assertEqual(config.grasp.antipodal_mesh.num_samples, 500)

  def _load_mesh_settings(self, settings):
    raw = yaml.safe_load(
      pathlib.Path("configs/omts/app_config.yaml").read_text()
    )
    raw["grasp"]["antipodal_mesh"].update(settings)
    path = pathlib.Path(self.create_tempdir().full_path) / "app_config.yaml"
    path.write_text(yaml.safe_dump(raw))
    return load_app_config(path)

  def test_loads_hand_e_pad_geometry(self):
    jaws = load_gripper_jaws("robotiq_hande")
    self.assertEqual(jaws.pad_width_m, 0.021)
    self.assertEqual(jaws.pad_overhang_m, 0.010)
    self.assertEqual(jaws.finger_thickness_m, 0.008)
    self.assertEqual(jaws.finger_reach_m, 0.029)
    self.assertEqual(jaws.contact_depth_m, 0.022)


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

  def test_names_the_scanned_banana_and_its_estimator(self):
    lab = load_app_config("configs/lab_bb_01/app_config.yaml")
    banana = with_workpiece(lab, "banana_scanned")
    self.assertEqual(
      banana.vision.scene_object_id, "ai.intrinsic.banana_scanned"
    )
    self.assertEqual(
      banana.vision.pose_estimator_id,
      "ai.intrinsic.banana_scanned_estimator_text",
    )

  def test_names_the_scanned_pliers_and_their_estimator(self):
    lab = load_app_config("configs/lab_bb_01/app_config.yaml")
    pliers = with_workpiece(lab, "pliers_scanned")
    self.assertEqual(
      pliers.vision.scene_object_id, "ai.intrinsic.pliers_scanned"
    )
    self.assertEqual(
      pliers.vision.pose_estimator_id,
      "ai.intrinsic.pliers_scanned_estimator_text",
    )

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


if __name__ == "__main__":
  absltest.main()
