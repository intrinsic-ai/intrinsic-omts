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

"""Structural invariants for checked-in GLB visual meshes under models/."""

import glob
import json
import pathlib
import struct
from typing import Any

from absl.testing import absltest

_TRANSFORM_KEYS = ("translation", "rotation", "scale", "matrix")


def _parse_glb_json(path: pathlib.Path) -> dict[str, Any]:
  """Reads and parses the JSON chunk of a binary glTF 2.0 (.glb) file."""
  raw = path.read_bytes()
  if len(raw) < 20:
    raise ValueError(f"{path} is too short ({len(raw)} bytes) to be a GLB.")
  magic, version, total_length = struct.unpack_from("<4sII", raw, 0)
  if magic != b"glTF" or version != 2 or total_length != len(raw):
    raise ValueError(
      f"{path} has invalid GLB header: magic={magic!r}, version={version}, "
      f"declared_len={total_length}, actual_len={len(raw)}"
    )
  json_length, chunk_type = struct.unpack_from("<I4s", raw, 12)
  if chunk_type != b"JSON":
    raise ValueError(f"{path} first chunk is {chunk_type!r}, expected b'JSON'.")
  return json.loads(raw[20 : 20 + json_length].decode("utf-8"))


class ModelGlbsTest(absltest.TestCase):
  """Validates checked-in GLB files under models/."""

  def test_glbs_are_valid_and_single_root_nodes_have_identity_transform(
    self,
  ) -> None:
    """Ensures single-root-node GLBs bake transforms into vertices.

    ROS 2 Lyrical/Rolling RViz (ros2/rviz#1482) right-multiplies R_x(+90 deg)
    onto Assimp's mRootNode->mTransformation instead of left-multiplying. When a
    GLB has a single root node with a non-identity transform, Assimp places that
    transform on mRootNode and flowstate_ros_bridge's compensating R_x(-90 deg)
    rotates the root translation into the wrong axis.
    """
    glb_paths = sorted(glob.glob("models/**/*.glb", recursive=True))
    self.assertNotEmpty(glb_paths)

    for rel_path in glb_paths:
      with self.subTest(path=rel_path):
        gltf = _parse_glb_json(pathlib.Path(rel_path))
        scenes = gltf.get("scenes", [])
        self.assertNotEmpty(scenes, f"{rel_path} declares no scenes.")
        scene_idx = gltf.get("scene", 0)
        root_nodes = scenes[scene_idx].get("nodes", [])
        if len(root_nodes) == 1:
          root_node = gltf["nodes"][root_nodes[0]]
          present = [k for k in _TRANSFORM_KEYS if k in root_node]
          self.assertEmpty(
            present,
            f"{rel_path} has a single root node with non-identity transform "
            f"fields {present}; bake transforms into vertices before export.",
          )


if __name__ == "__main__":
  absltest.main()
