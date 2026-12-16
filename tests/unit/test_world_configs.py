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

"""Parses every checked-in world update config as the proto it claims to be.

A missing brace in configs/omts/scene.updates.pbtxt survived three commits
because nothing in the build ever parsed the file. The application and
//tools/world:apply_scene_updates consume these at runtime on the cell,
which is a poor place to discover a syntax error.
"""

import ast
import glob
import math
import os

from absl.testing import absltest
from google.protobuf import (
  any_pb2,
  descriptor_pool,
  message_factory,
  text_format,
)
from intrinsic.assets.build_defs import asset_pb2
from intrinsic.assets.services.proto import service_manifest_pb2
from intrinsic.icon.control.parts.hal.adio_part import (
  hal_adio_part_config_pb2,
)
from intrinsic.icon.control.parts.hal.arm_part import (
  hal_arm_part_config_pb2,
)
from intrinsic.icon.control.parts.hal.force_torque_sensor_part import (
  hal_force_torque_sensor_part_config_pb2,
)
from intrinsic.icon.hal.proto import hardware_module_config_pb2
from intrinsic.icon.hardware_modules.universal_robots import (
  config_pb2 as ur_module_config_pb2,
)
from intrinsic.icon.server.config import icon_main_config_pb2
from intrinsic.perception.proto.v1 import camera_config_pb2
from intrinsic.perception.skills.calibration import sample_calibration_poses_pb2
from intrinsic.world.proto import object_world_updates_pb2

from src.core.config import load_app_config
from third_party.intrinsic_moveit.proto import moveit_planning_service_pb2
from tools.world.apply_scene_updates import DEFAULT_UPDATE_FILES

# Ensure all google.protobuf.Any payload descriptors are registered in the pool.
_REGISTERED_ANY_DESCRIPTORS = (
  hal_adio_part_config_pb2.HalADIOPartConfig.DESCRIPTOR,
  hal_arm_part_config_pb2.HalArmPartConfig.DESCRIPTOR,
  hal_force_torque_sensor_part_config_pb2.HalForceTorqueSensorPartConfig.DESCRIPTOR,
  hardware_module_config_pb2.HardwareModuleConfig.DESCRIPTOR,
  ur_module_config_pb2.UniversalRobotsModuleConfig.DESCRIPTOR,
  icon_main_config_pb2.IconMainConfig.DESCRIPTOR,
  camera_config_pb2.CameraConfig.DESCRIPTOR,
  moveit_planning_service_pb2.MoveItPlanningServiceConfig.DESCRIPTOR,
)

# Every world update config is expected to be an ObjectWorldUpdates. Configs
# that are not world updates, such as calibration_waypoints.pbtxt, are excluded
# by the naming convention rather than by an explicit list. The leading "*" is
# the robot cell directory, or "common".
_UPDATES_GLOB = "configs/*/*.updates.pbtxt"
_TEXTPROTO_GLOB = "configs/*/*.textproto"

# The frame names are a published interface: the application and
# tools/jogging/move_to_frame.py refer to them by name. lab_bb_01 has no
# vise, so it declares no vise_* frames.
_EXPECTED_SCENE_FRAMES = {
  "configs/omts/scene.updates.pbtxt": [
    "vise_pre_place",
    "vise_place",
    "machine_approach",
    "work_view",
    "view",
    "transit",
    "vise_view",
    "grasp",
    "pre_grasp",
  ],
  "configs/lab_bb_01/scene.updates.pbtxt": [
    "grasp",
    "pre_grasp",
    "pre_place_vise",
    "place_vise",
    "machine_approach",
    "view",
  ],
}


def _config_paths() -> list[str]:
  """Returns the world update configs, resolved from the runfiles root."""
  return sorted(glob.glob(_UPDATES_GLOB))


def _textproto_paths() -> list[str]:
  """Returns all .textproto service configs and manifests under configs/."""
  return sorted(glob.glob(_TEXTPROTO_GLOB))


def _find_runfile(suffix: str) -> str:
  """Returns the first runfile path ending with `suffix`."""
  search_roots = [
    r
    for r in (
      os.environ.get("TEST_SRCDIR"),
      os.environ.get("PYTHON_RUNFILES"),
      "..",
      ".",
    )
    if r and os.path.isdir(r)
  ]
  for root in search_roots:
    for dirpath, _, filenames in os.walk(root):
      for fname in filenames:
        full_path = os.path.join(dirpath, fname)
        if full_path.endswith(suffix):
          return full_path
  raise FileNotFoundError(f"Could not find runfile '{suffix}'.")


def _load_asset_info_descriptor_pool(
  asset_info_suffix: str,
) -> descriptor_pool.DescriptorPool:
  """Loads a FileDescriptorSet from a Bazel-built .asset_info.binpb runfile."""
  with open(_find_runfile(asset_info_suffix), "rb") as f:
    info = asset_pb2.AssetInfo.FromString(f.read())
  pool = descriptor_pool.DescriptorPool()
  for file_proto in info.file_descriptor_set.file:
    pool.Add(file_proto)
  return pool


def _icon_digital_input_export_names(icon_config_path: str) -> set[str]:
  """Extracts all exported `digital_inputs` block names from an ICON config."""
  with open(icon_config_path, encoding="utf-8") as f:
    any_msg = text_format.Parse(f.read(), any_pb2.Any())
  icon_cfg = icon_main_config_pb2.IconMainConfig()
  if not any_msg.Unpack(icon_cfg):
    raise AssertionError(
      f"Failed to unpack IconMainConfig from {icon_config_path}"
    )
  exports: set[str] = set()
  for part in icon_cfg.realtime_control_config.parts_by_name.values():
    adio_cfg = hal_adio_part_config_pb2.HalADIOPartConfig()
    if part.config.Unpack(adio_cfg):
      exports.update(inp.export_name for inp in adio_cfg.digital_inputs)
  return exports


def _load_updates_proto(
  path: str,
) -> object_world_updates_pb2.ObjectWorldUpdates | None:
  """Loads and parses an ObjectWorldUpdates proto from the given path."""
  if not os.path.exists(path):
    return None
  with open(path, encoding="utf-8") as f:
    return text_format.Parse(
      f.read(), object_world_updates_pb2.ObjectWorldUpdates()
    )


class WorldUpdateConfigsTest(absltest.TestCase):
  def test_configs_are_present(self):
    # Guards against the glob silently matching nothing, which would make
    # every other assertion in this file vacuous.
    self.assertNotEmpty(
      _config_paths(),
      f"No configs matched {_UPDATES_GLOB} from {os.getcwd()}.",
    )

  def test_every_config_parses_as_object_world_updates(self):
    for path in _config_paths():
      with self.subTest(path=path):
        with open(path, encoding="utf-8") as f:
          contents = f.read()
        updates = object_world_updates_pb2.ObjectWorldUpdates()
        text_format.Parse(contents, updates)
        self.assertNotEmpty(
          updates.updates, f"{path} parsed but declares no updates."
        )

  def test_scene_declares_the_expected_frames(self):
    for path, expected in _EXPECTED_SCENE_FRAMES.items():
      with self.subTest(path=path):
        updates = _load_updates_proto(path)
        self.assertIsNotNone(updates, f"{path} is missing from {os.getcwd()}.")
        created = [
          update.create_frame.new_frame_name
          for update in updates.updates
          if update.HasField("create_frame")
        ]
        self.assertCountEqual(created, expected)

  def test_ur_module_initial_joint_positions(self):
    for cell in ("omts", "lab_bb_01"):
      with self.subTest(cell=cell):
        path = f"configs/{cell}/ur_module.attachments.updates.pbtxt"
        updates = _load_updates_proto(path)
        self.assertIsNotNone(updates, f"{path} is missing from {os.getcwd()}.")
        joint_updates = [
          update.update_object_joints
          for update in updates.updates
          if update.HasField("update_object_joints")
          and update.update_object_joints.object.by_name.object_name
          == "ur_module"
        ]
        self.assertLen(joint_updates, 1)
        joints = list(joint_updates[0].joint_positions)
        self.assertLen(joints, 6)
        for angle in joints:
          self.assertTrue(math.isfinite(angle))

        limits_proto = _load_updates_proto(
          f"configs/{cell}/ur_module.limits.updates.pbtxt"
        )
        if limits_proto is not None:
          limits = limits_proto.updates[
            0
          ].update_object_joints.joint_application_limits
          for idx, (angle, lo, hi) in enumerate(
            zip(
              joints,
              limits.min_position.values,
              limits.max_position.values,
              strict=True,
            )
          ):
            self.assertGreaterEqual(angle, lo, f"{cell} joint {idx} < min")
            self.assertLessEqual(angle, hi, f"{cell} joint {idx} > max")

  def test_solution_applies_joint_positions_before_limits(self):
    """ur_module.attachments.updates.pbtxt must precede ur_module.limits.updates.pbtxt.

    ObjectWorld validates that the robot's current joint positions fall inside
    any new `joint_application_limits`. Upstream UR assets initialize at a
    default pose (J1 = -1.45 rad) outside lab_bb_01's [0, pi] branch limit, so
    setting `joint_positions` first in `object_world_updates` is required.
    """
    with open("BUILD", encoding="utf-8") as f:
      tree = ast.parse(f.read(), filename="BUILD")

    checked_branches = 0
    for node in ast.walk(tree):
      if (
        isinstance(node, ast.Call)
        and isinstance(node.func, ast.Name)
        and node.func.id == "intrinsic_solution"
      ):
        for kw in node.keywords:
          if kw.arg != "object_world_updates":
            continue
          self.assertIsInstance(kw.value, ast.Call)
          assert isinstance(kw.value, ast.Call)
          select_dict = kw.value.args[0]
          self.assertIsInstance(select_dict, ast.Dict)
          assert isinstance(select_dict, ast.Dict)
          for key_node, val_node in zip(
            select_dict.keys, select_dict.values, strict=True
          ):
            self.assertIsInstance(val_node, ast.List)
            assert isinstance(val_node, ast.List)
            entries = [
              elt.value
              for elt in val_node.elts
              if isinstance(elt, ast.Constant) and isinstance(elt.value, str)
            ]
            att_idx = [
              i
              for i, e in enumerate(entries)
              if e.endswith("ur_module.attachments.updates.pbtxt")
            ]
            lim_idx = [
              i
              for i, e in enumerate(entries)
              if e.endswith("ur_module.limits.updates.pbtxt")
            ]
            self.assertLen(
              att_idx, 1, f"Branch {ast.dump(key_node)}: {entries}"
            )
            self.assertLen(
              lim_idx, 1, f"Branch {ast.dump(key_node)}: {entries}"
            )
            self.assertLess(
              att_idx[0],
              lim_idx[0],
              f"Branch {ast.dump(key_node)} applies limits before joint_positions",
            )
            checked_branches += 1
    self.assertGreaterEqual(checked_branches, 4)

  def test_align_robot_is_single_source_of_ur_module_base_transform(self):
    """Only align_robot.updates.pbtxt may update the enclosure -> ur_module base transform."""
    for cell in ("omts", "lab_bb_01"):
      with self.subTest(cell=cell):
        align_path = f"configs/{cell}/align_robot.updates.pbtxt"
        align_updates = _load_updates_proto(align_path)
        self.assertIsNotNone(align_updates)
        align_targets = [
          u.update_transform.node_to_update.by_name.object.object_name
          for u in align_updates.updates
          if u.HasField("update_transform")
        ]
        self.assertEqual(align_targets, ["ur_module"])

        attachments_path = f"configs/{cell}/ur_module.attachments.updates.pbtxt"
        attachments_updates = _load_updates_proto(attachments_path)
        self.assertIsNotNone(attachments_updates)
        attachment_obj_targets = [
          u.update_transform.node_to_update.by_name.object.object_name
          for u in attachments_updates.updates
          if u.HasField("update_transform")
          and u.update_transform.node_to_update.by_name.HasField("object")
        ]
        self.assertNotIn(
          "ur_module",
          attachment_obj_targets,
          f"{attachments_path} must not duplicate the ur_module base transform "
          f"from {align_path}.",
        )

  def test_ur_module_application_limits(self):
    """wrist_3_joint of the omts UR5e is limited to [-210 deg, +220 deg]."""
    path = "configs/omts/ur_module.limits.updates.pbtxt"
    updates = _load_updates_proto(path)
    self.assertIsNotNone(updates, f"{path} is missing from {os.getcwd()}.")
    limit_updates = [
      update.update_object_joints
      for update in updates.updates
      if update.HasField("update_object_joints")
      and update.update_object_joints.HasField("joint_application_limits")
    ]
    self.assertLen(limit_updates, 1)
    limits = limit_updates[0].joint_application_limits
    # JointLimitsUpdate replaces a field as a whole, so a partial vector would
    # be rejected by the world service at runtime.
    self.assertLen(limits.min_position.values, 6)
    self.assertLen(limits.max_position.values, 6)
    self.assertAlmostEqual(
      limits.min_position.values[5], math.radians(-210), places=6
    )
    self.assertAlmostEqual(
      limits.max_position.values[5], math.radians(220), places=6
    )
    # Application limits must stay inside the UR5e system limits.
    for value in limits.min_position.values:
      self.assertGreaterEqual(value, -2 * math.pi)
    for value in limits.max_position.values:
      self.assertLessEqual(value, 2 * math.pi)

  def test_lab_bb_01_ur_module_application_limits(self):
    """wrist_3_joint of the lab_bb_01 UR3e is limited to [-130 deg, +60 deg]."""
    path = "configs/lab_bb_01/ur_module.limits.updates.pbtxt"
    updates = _load_updates_proto(path)
    self.assertIsNotNone(updates, f"{path} is missing from {os.getcwd()}.")
    limit_updates = [
      update.update_object_joints
      for update in updates.updates
      if update.HasField("update_object_joints")
      and update.update_object_joints.HasField("joint_application_limits")
    ]
    self.assertLen(limit_updates, 1)
    limits = limit_updates[0].joint_application_limits
    self.assertLen(limits.min_position.values, 6)
    self.assertLen(limits.max_position.values, 6)
    self.assertAlmostEqual(
      limits.min_position.values[5], math.radians(-130), places=6
    )
    self.assertAlmostEqual(
      limits.max_position.values[5], math.radians(60), places=6
    )
    for lo, hi in zip(
      limits.min_position.values, limits.max_position.values, strict=True
    ):
      self.assertLess(lo, hi)
      self.assertGreaterEqual(lo, -2 * math.pi)
      self.assertLessEqual(hi, 2 * math.pi)

  def test_lab_bb_01_camera_mount_and_gripper_offset(self):
    """lab_bb_01 models the 15 mm Orbbec ISO-50 mount between flange and gripper."""
    attachments = _load_updates_proto(
      "configs/lab_bb_01/ur_module.attachments.updates.pbtxt"
    )
    self.assertIsNotNone(attachments)
    gripper_transforms = [
      u.update_transform
      for u in attachments.updates
      if u.HasField("update_transform")
      and u.update_transform.node_to_update.by_name.object.object_name
      == "gripper"
    ]
    self.assertLen(gripper_transforms, 1)
    pos = gripper_transforms[0].a_t_b.position
    self.assertAlmostEqual(pos.x, 0.0, places=6)
    self.assertAlmostEqual(pos.y, 0.0, places=6)
    self.assertAlmostEqual(pos.z, 0.015, places=6)

    mount_updates = _load_updates_proto(
      "configs/lab_bb_01/camera_mount.updates.pbtxt"
    )
    self.assertIsNotNone(mount_updates)
    mount_transforms = [
      u.update_transform
      for u in mount_updates.updates
      if u.HasField("update_transform")
      and u.update_transform.node_to_update.by_name.object.object_name
      == "camera_mount"
    ]
    self.assertLen(mount_transforms, 1)
    self.assertEqual(
      mount_transforms[0].node_a.by_name.frame.object_name, "ur_module"
    )
    self.assertEqual(
      mount_transforms[0].node_a.by_name.frame.frame_name, "flange"
    )

  def test_app_config_frames_exist_in_cell_scene_updates(self):
    """Every static frame referenced by app_config.yaml must exist in scene.updates.pbtxt."""
    for cell in ("omts", "lab_bb_01"):
      with self.subTest(cell=cell):
        app_cfg = load_app_config(f"configs/{cell}/app_config.yaml")
        scene_updates = _load_updates_proto(
          f"configs/{cell}/scene.updates.pbtxt"
        )
        self.assertIsNotNone(scene_updates)
        scene_frames = {
          update.create_frame.new_frame_name
          for update in scene_updates.updates
          if update.HasField("create_frame")
        }
        required_static_frames = [
          app_cfg.frames.view_frame,
          app_cfg.frames.machine_approach_frame,
          app_cfg.frames.preplace_vise_frame,
          app_cfg.frames.place_vise_frame,
        ]
        if app_cfg.frames.transit_frame:
          required_static_frames.append(app_cfg.frames.transit_frame)
        for frame_name in required_static_frames:
          self.assertIn(
            frame_name,
            scene_frames,
            f"Frame '{frame_name}' in configs/{cell}/app_config.yaml is not "
            f"defined in configs/{cell}/scene.updates.pbtxt",
          )

  def test_apply_scene_updates_default_files_exist(self):
    """Every default update file in apply_scene_updates must exist and parse."""
    for path in DEFAULT_UPDATE_FILES:
      with self.subTest(path=path):
        self.assertTrue(os.path.exists(path), f"Missing default file: {path}")
        self.assertIsNotNone(_load_updates_proto(path))

  def test_calibration_waypoints_parses_with_valid_6dof_joints(self):
    """Validates configs/omts/calibration_waypoints.pbtxt schema and joint vectors."""
    path = "configs/omts/calibration_waypoints.pbtxt"
    self.assertTrue(os.path.exists(path))
    result = sample_calibration_poses_pb2.SampleCalibrationPosesResult()
    with open(path, encoding="utf-8") as f:
      text_format.Parse(f.read(), result)
    self.assertGreaterEqual(len(result.sample_calibration_poses_result), 3)
    for idx, wp in enumerate(result.sample_calibration_poses_result):
      self.assertTrue(
        wp.HasField("joint_position"), f"Waypoint {idx} missing joint_position"
      )
      self.assertLen(wp.joint_position.joints, 6)
      for angle in wp.joint_position.joints:
        self.assertTrue(math.isfinite(angle))

  def _assert_schunk_vise_config(self, path: str, contents: str) -> None:
    pool = _load_asset_info_descriptor_pool(
      "pinch_gripper_realtime_control_service.asset_info.binpb"
    )
    any_desc = pool.FindMessageTypeByName("google.protobuf.Any")
    any_msg = message_factory.GetMessageClass(any_desc)()
    text_format.Parse(contents, any_msg, descriptor_pool=pool)
    self.assertTrue(any_msg.type_url, f"{path} produced empty type_url")
    self.assertTrue(any_msg.value, f"{path} produced empty serialized payload")

    cfg_desc = pool.FindMessageTypeByName(
      "intrinsic_proto.gripper_service.PinchGripperRealtimeControlServiceConfig"
    )
    cfg_msg = message_factory.GetMessageClass(cfg_desc)()
    self.assertTrue(any_msg.Unpack(cfg_msg))
    self.assertTrue(cfg_msg.service_instance_name)
    self.assertTrue(cfg_msg.is_default_closed)

    cell_dir = os.path.dirname(path)
    app_cfg = load_app_config(os.path.join(cell_dir, "app_config.yaml"))
    self.assertIsNotNone(app_cfg.machine)
    assert app_cfg.machine is not None
    block = app_cfg.machine.output_block_name
    close_key = f"{block}.{app_cfg.machine.vise_close_pin}"
    open_key = f"{block}.{app_cfg.machine.vise_open_pin}"
    self.assertEqual(
      dict(cfg_msg.signals.grasp.bool_values),
      {close_key: True, open_key: False},
    )
    self.assertEqual(
      dict(cfg_msg.signals.release.bool_values),
      {open_key: True, close_key: False},
    )

    gripping_signals = dict(cfg_msg.signals.gripping_indicated.bool_values)
    self.assertNotEmpty(gripping_signals)
    digital_input_blocks = _icon_digital_input_export_names(
      os.path.join(cell_dir, "icon_config.textproto")
    )
    for signal_key, expected_state in gripping_signals.items():
      signal_block, _, _ = signal_key.partition(".")
      self.assertIn(
        signal_block,
        digital_input_blocks,
        f"gripping_indicated key '{signal_key}' must reference an exported "
        f"digital_inputs block in icon_config.textproto ({digital_input_blocks})",
      )
      self.assertTrue(expected_state)

  def _assert_any_service_config(self, path: str, contents: str) -> None:
    any_msg = any_pb2.Any()
    text_format.Parse(contents, any_msg)
    self.assertTrue(any_msg.type_url, f"{path} produced empty type_url")
    self.assertTrue(any_msg.value, f"{path} produced empty serialized payload")

    if path.endswith("icon_config.textproto"):
      icon_cfg = icon_main_config_pb2.IconMainConfig()
      self.assertTrue(any_msg.Unpack(icon_cfg))
      self.assertGreater(icon_cfg.control_frequency_hz, 0)
      self.assertIn("arm", icon_cfg.realtime_control_config.parts_by_name)
    elif path.endswith("ur_module_config.textproto"):
      hw_cfg = hardware_module_config_pb2.HardwareModuleConfig()
      self.assertTrue(any_msg.Unpack(hw_cfg))
      ur_cfg = ur_module_config_pb2.UniversalRobotsModuleConfig()
      self.assertTrue(hw_cfg.module_config.Unpack(ur_cfg))
      self.assertTrue(ur_cfg.robot_ip)
    elif path.endswith("gemini_device_config.textproto"):
      cam_cfg = camera_config_pb2.CameraConfig()
      self.assertTrue(any_msg.Unpack(cam_cfg))
      self.assertEqual(cam_cfg.identifier.ros.driver_type, "orbbec")
    elif path.endswith("moveit_planning_service_config.textproto"):
      moveit_cfg = moveit_planning_service_pb2.MoveItPlanningServiceConfig()
      self.assertTrue(any_msg.Unpack(moveit_cfg))
      self.assertIn(
        "svc.cluster.local", moveit_cfg.intrinsic_core_ingress_address
      )
      self.assertIn("svc.cluster.local", moveit_cfg.zenoh_router_address)
      self.assertEqual(moveit_cfg.robot_base_frame_id, "ur_module/base_link")
      self.assertFalse(moveit_cfg.use_mock_hardware)
      if "/lab_bb_01/" in path:
        self.assertEqual(moveit_cfg.robot_config, "lab_bb_01")
    else:
      self.fail(f"Unhandled .textproto config file: {path}")

  def test_every_textproto_service_config_and_manifest_parses(self):
    """Validates all checked-in .textproto service configs and manifests against their proto schemas."""
    textproto_files = _textproto_paths()
    self.assertNotEmpty(textproto_files)

    for path in textproto_files:
      with self.subTest(path=path):
        with open(path, encoding="utf-8") as f:
          contents = f.read()

        if path.endswith("_manifest.textproto"):
          manifest = service_manifest_pb2.ServiceManifest()
          text_format.Parse(contents, manifest)
          self.assertTrue(manifest.metadata.id.package)
          self.assertTrue(manifest.metadata.id.name)
        elif path.endswith("schunk_vise_config.textproto"):
          self._assert_schunk_vise_config(path, contents)
        else:
          self._assert_any_service_config(path, contents)


if __name__ == "__main__":
  absltest.main()
