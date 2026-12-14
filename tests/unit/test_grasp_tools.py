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

"""Offline grasp tools: planner settings, rest pose and grasp plots."""

import dataclasses
import pathlib

import numpy as np
import yaml
from absl.testing import absltest

from src.core.config import load_gripper_jaws
from src.grasping import candidates
from src.grasping.params import SEARCH_FIELDS
from tools.grasping import benchmark_grasps, grasp_tool_lib, plot_grasps


class GraspToolsTest(absltest.TestCase):
  def test_load_setup_uses_the_app_config(self):
    setup = grasp_tool_lib.load_setup(grasp_tool_lib.DEFAULT_CONFIG)

    jaws = load_gripper_jaws("robotiq_hande")
    self.assertEqual(
      setup.gripper, candidates.GripperModel(**dataclasses.asdict(jaws))
    )
    config_text = pathlib.Path(grasp_tool_lib.DEFAULT_CONFIG).read_text(
      encoding="utf-8"
    )
    mesh = yaml.safe_load(config_text)["grasp"]["antipodal_mesh"]
    raw = {key: value for key, value in mesh.items() if key in SEARCH_FIELDS}
    self.assertEqual(setup.search, candidates.SearchParams(**raw))

  def test_load_setup_requires_a_gripper(self):
    lines = (
      pathlib.Path("configs/omts/app_config.yaml")
      .read_text(encoding="utf-8")
      .splitlines(keepends=True)
    )
    kept = [line for line in lines if not line.strip().startswith("gripper: ")]
    self.assertLen(kept, len(lines) - 1)
    config_path = self.create_tempfile(content="".join(kept)).full_path

    with self.assertRaisesRegex(ValueError, "antipodal_mesh.gripper"):
      grasp_tool_lib.load_setup(config_path)

  def test_rest_pose_puts_the_lowest_vertex_on_the_ground(self):
    vertices = np.array(
      [
        [x, y, z]
        for x in (-0.01, 0.01)
        for y in (-0.01, 0.01)
        for z in (-0.02, 0.01)
      ]
    )

    pose = grasp_tool_lib.rest_pose(vertices)

    np.testing.assert_array_equal(pose[:3, :3], np.eye(3))
    np.testing.assert_allclose(pose[:3, 3], [0.0, 0.0, 0.02])

  def test_run_writes_a_png(self):
    output_dir = self.create_tempdir().full_path

    status = plot_grasps.run(
      ["models/banana/banana.glb"],
      grasp_tool_lib.DEFAULT_CONFIG,
      5,
      output_dir,
    )

    self.assertEqual(status, 0)
    png = pathlib.Path(output_dir, "banana_grasps.png")
    self.assertStartsWith(png.read_bytes(), b"\x89PNG")

  def test_run_without_grasps_returns_1_and_writes_a_png(self):
    config_text = pathlib.Path(grasp_tool_lib.DEFAULT_CONFIG).read_text(
      encoding="utf-8"
    )
    # A 0.5 m edge margin leaves no room for contacts on the banana.
    custom_text = config_text.replace(
      "contact_edge_margin_m: 0.005", "contact_edge_margin_m: 0.5"
    )
    self.assertNotEqual(custom_text, config_text)
    config_path = self.create_tempfile(content=custom_text).full_path
    output_dir = self.create_tempdir().full_path

    status = plot_grasps.run(
      ["models/banana/banana.glb"], config_path, 5, output_dir
    )

    self.assertEqual(status, 1)
    png = pathlib.Path(output_dir, "banana_grasps.png")
    self.assertStartsWith(png.read_bytes(), b"\x89PNG")

  def test_run_rejects_a_negative_top(self):
    output_dir = self.create_tempdir().full_path

    with self.assertRaisesRegex(ValueError, "top"):
      plot_grasps.run(
        ["models/banana/banana.glb"],
        grasp_tool_lib.DEFAULT_CONFIG,
        -1,
        output_dir,
      )

  def test_run_on_a_missing_glb_raises(self):
    output_dir = self.create_tempdir().full_path
    missing = str(pathlib.Path(output_dir, "missing.glb"))

    with self.assertRaises(FileNotFoundError):
      plot_grasps.run([missing], grasp_tool_lib.DEFAULT_CONFIG, 5, output_dir)

  def test_benchmark_times_each_repeat(self):
    setup = grasp_tool_lib.load_setup(grasp_tool_lib.DEFAULT_CONFIG)

    results = benchmark_grasps.benchmark(["models/banana/banana.glb"], setup, 2)

    self.assertLen(results, 1)
    self.assertLen(results[0].seconds, 2)
    for seconds in results[0].seconds:
      self.assertGreater(seconds, 0.0)
    self.assertGreater(results[0].grasps, 0)
    table = benchmark_grasps.format_table(results, setup, 2)
    self.assertIn(
      "| Model | Triangles | Grasps | Median s | Min s | Max s |", table
    )
    self.assertIn("| banana |", table)

  def test_benchmark_rejects_zero_repeats(self):
    setup = grasp_tool_lib.load_setup(grasp_tool_lib.DEFAULT_CONFIG)

    with self.assertRaisesRegex(ValueError, "repeats"):
      benchmark_grasps.benchmark(["models/banana/banana.glb"], setup, 0)


if __name__ == "__main__":
  absltest.main()
