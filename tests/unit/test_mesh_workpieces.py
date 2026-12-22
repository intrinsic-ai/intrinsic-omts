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

"""Every mesh workpiece has grasp candidates on its mesh in its scene pose."""

import math
import pathlib

import numpy as np
from absl.testing import absltest
from google.protobuf import text_format
from intrinsic.math.python import data_types
from intrinsic.world.proto import object_world_updates_pb2

from src.core.config import load_gripper_jaws
from src.grasping import candidates, mesh

# (workpiece, scene updates placing it, its visual mesh)
_WORKPIECES = (
  (
    "raw_stock_2x3x5",
    "configs/lab_bb_01/scene.updates.pbtxt",
    "models/raw_stock_2x3x5/base_visual.glb",
  ),
  (
    "banana",
    "configs/lab_bb_01_objects/banana.updates.pbtxt",
    "models/banana/banana.glb",
  ),
  (
    "banana_scanned",
    "configs/lab_bb_01_objects/banana_scanned.updates.pbtxt",
    "models/banana_scanned/banana_scanned.glb",
  ),
  (
    "bracket",
    "configs/lab_bb_01_objects/bracket.updates.pbtxt",
    "models/bracket/bracket.glb",
  ),
  (
    "pliers_scanned",
    "configs/lab_bb_01_objects/pliers_scanned.updates.pbtxt",
    "models/pliers_scanned/pliers_scanned.glb",
  ),
)

# Visible top of the lab_bb_01 table (bluebird workcell; the Gazebo
# collision box top is at 0.650).
_TABLE_TOP_Z_M = 0.6514
# Scanned parts start this far above the table and settle onto it.
_SPAWN_DROP_M = 0.002


def _scene_pose(scene_path, object_name):
  updates = text_format.Parse(
    pathlib.Path(scene_path).read_text(encoding="utf-8"),
    object_world_updates_pb2.ObjectWorldUpdates(),
  )
  for update in updates.updates:
    transform = update.update_transform
    if transform.node_to_update.by_name.object.object_name == object_name:
      q = transform.a_t_b.orientation
      norm = math.hypot(q.x, q.y, q.z, q.w)
      p = transform.a_t_b.position
      return data_types.Pose3(
        data_types.Rotation3(
          data_types.Quaternion(
            [q.x / norm, q.y / norm, q.z / norm, q.w / norm]
          )
        ),
        [p.x, p.y, p.z],
      ).matrix4x4()
  raise AssertionError(f"{object_name} is not placed in {scene_path}")


class MeshWorkpiecesTest(absltest.TestCase):
  def test_workpieces_have_grasp_candidates(self):
    gripper = load_gripper_jaws("robotiq_hande")
    for workpiece, scene_path, mesh_path in _WORKPIECES:
      with self.subTest(workpiece=workpiece):
        found = candidates.top_down_grasps(
          *mesh.read_glb(mesh_path), _scene_pose(scene_path, workpiece), gripper
        )
        self.assertNotEmpty(found)
        for candidate in found:
          self.assertBetween(
            candidate.width_m, gripper.min_width_m, gripper.max_width_m
          )

  def test_grasps_keep_the_part_below_the_finger_mounts(self):
    # From the Hand-E colliders: the mounts end 9.5 mm above `tool_frame`. The
    # skill keeps a collision margin of 2 mm.
    highest_top_above_tool_m = 0.0095 - 0.002
    gripper = load_gripper_jaws("robotiq_hande")
    for workpiece, scene_path, mesh_path in _WORKPIECES:
      with self.subTest(workpiece=workpiece):
        pose = _scene_pose(scene_path, workpiece)
        vertices, triangles = mesh.read_glb(mesh_path)
        top_z = (vertices @ pose[:3, :3].T + pose[:3, 3])[:, 2].max()
        for candidate in candidates.top_down_grasps(
          vertices, triangles, pose, gripper
        ):
          self.assertLess(
            top_z - candidate.grasp[2, 3], highest_top_above_tool_m
          )

  def test_scanned_workpieces_start_just_above_the_table(self):
    scanned = [w for w in _WORKPIECES if w[0].endswith("_scanned")]
    self.assertNotEmpty(scanned)
    for workpiece, scene_path, mesh_path in scanned:
      with self.subTest(workpiece=workpiece):
        pose = _scene_pose(scene_path, workpiece)
        np.testing.assert_array_equal(pose[:3, :3], np.eye(3))
        vertices, _ = mesh.read_glb(mesh_path)
        self.assertAlmostEqual(
          float(pose[2, 3] + vertices[:, 2].min()),
          _TABLE_TOP_Z_M + _SPAWN_DROP_M,
          places=6,
        )


if __name__ == "__main__":
  absltest.main()
