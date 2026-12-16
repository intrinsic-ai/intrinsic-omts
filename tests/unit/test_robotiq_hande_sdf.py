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

"""Geometric invariants for the OMTS-patched Robotiq Hand-E SDF."""

import os
import xml.etree.ElementTree as ET
from dataclasses import dataclass

import yaml
from absl.testing import absltest

_SDF_RUNFILE_SUFFIX = (
  "standard_tooling/robotiq_hande/robotiq_hande/robotiq_hande.sdf"
)
_GRIPPERS_YAML = "configs/common/grippers.yaml"
_EXPECTED_FINGER_BOX_NAMES = (
  "collision_finger_tip",
  "collision_finger_stem",
  "collision_finger_mount",
)


@dataclass(frozen=True)
class _BoxAabb:
  """Axis-aligned bounding box in link-local meters."""

  name: str
  x_min: float
  x_max: float
  y_min: float
  y_max: float
  z_min: float
  z_max: float

  def translated_x(self, dx: float) -> "_BoxAabb":
    """Returns a copy translated along X by `dx` meters."""
    return _BoxAabb(
      name=self.name,
      x_min=self.x_min + dx,
      x_max=self.x_max + dx,
      y_min=self.y_min,
      y_max=self.y_max,
      z_min=self.z_min,
      z_max=self.z_max,
    )

  def overlaps(self, other: "_BoxAabb", tol: float = 1e-9) -> bool:
    """Returns True if two AABBs strictly overlap beyond `tol`."""
    return (
      self.x_min < other.x_max - tol
      and other.x_min < self.x_max - tol
      and self.y_min < other.y_max - tol
      and other.y_min < self.y_max - tol
      and self.z_min < other.z_max - tol
      and other.z_min < self.z_max - tol
    )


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


def _parse_pose(elem: ET.Element | None) -> tuple[float, ...]:
  """Parses an SDF `<pose>` element into a 6-tuple (defaults to zeros)."""
  if elem is None or not elem.text:
    return (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
  values = tuple(float(v) for v in elem.text.split())
  if len(values) != 6:
    raise ValueError(f"Expected 6 pose components, got {values}")
  return values


def _parse_box_aabb(collision_elem: ET.Element) -> _BoxAabb:
  """Converts an axis-aligned box `<collision>` into a `_BoxAabb`."""
  name = collision_elem.attrib["name"]
  px, py, pz, roll, pitch, yaw = _parse_pose(collision_elem.find("pose"))
  if any(abs(a) > 1e-9 for a in (roll, pitch, yaw)):
    raise ValueError(
      f"Collider '{name}' has non-zero rotation ({roll}, {pitch}, {yaw})."
    )
  size_elem = collision_elem.find("geometry/box/size")
  if size_elem is None or not size_elem.text:
    raise ValueError(f"Collider '{name}' is not a <box> geometry.")
  sx, sy, sz = (float(v) for v in size_elem.text.split())
  return _BoxAabb(
    name=name,
    x_min=px - sx / 2.0,
    x_max=px + sx / 2.0,
    y_min=py - sy / 2.0,
    y_max=py + sy / 2.0,
    z_min=pz - sz / 2.0,
    z_max=pz + sz / 2.0,
  )


class RobotiqHandeSdfTest(absltest.TestCase):
  """Verifies OMTS's patched Robotiq Hand-E finger colliders and stroke limits."""

  def setUp(self) -> None:
    super().setUp()
    sdf_path = _find_runfile(_SDF_RUNFILE_SUFFIX)
    self._root = ET.parse(sdf_path).getroot()
    self._links = {
      link.attrib["name"]: link for link in self._root.findall("model/link")
    }
    self._joints = {
      joint.attrib["name"]: joint for joint in self._root.findall("model/joint")
    }

  def _joint_limits(self, joint_name: str) -> tuple[float, float]:
    joint = self._joints[joint_name]
    lower = float(joint.findtext("axis/limit/lower", default="nan"))
    upper = float(joint.findtext("axis/limit/upper", default="nan"))
    return (lower, upper)

  def _finger_boxes(self, link_name: str) -> dict[str, _BoxAabb]:
    link = self._links[link_name]
    collisions = {c.attrib["name"]: c for c in link.findall("collision")}
    self.assertNotIn("collision1", collisions)
    self.assertNotIn("collision2", collisions)
    for expected in _EXPECTED_FINGER_BOX_NAMES:
      self.assertIn(expected, collisions)
    return {
      name: _parse_box_aabb(collisions[name])
      for name in _EXPECTED_FINGER_BOX_NAMES
    }

  def test_fingers_at_original_hande_position_and_stroke_limits(self) -> None:
    """Fingers sit at the original Hand-E position with 0..24 mm stroke per jaw."""
    pose1 = _parse_pose(self._links["gripper_finger1"].find("pose"))
    pose2 = _parse_pose(self._links["gripper_finger2"].find("pose"))
    self.assertEqual(pose1, (0.0, 0.0, 0.0, 0.0, 0.0, 0.0))
    self.assertEqual(pose2, (0.0, 0.0, 0.0, 0.0, 0.0, 0.0))

    for joint_name in ("finger1", "finger2"):
      lower, upper = self._joint_limits(joint_name)
      self.assertAlmostEqual(lower, 0.0, places=6)
      self.assertAlmostEqual(upper, 0.024, places=6)

  def test_finger_colliders_match_flat_al_finger_cad_and_mirror_symmetry(
    self,
  ) -> None:
    """Colliders span Z in [0.1115, 0.157] m with 8 mm padded tip and mirror symmetry."""
    boxes1 = self._finger_boxes("gripper_finger1")
    boxes2 = self._finger_boxes("gripper_finger2")

    tip1 = boxes1["collision_finger_tip"]
    stem1 = boxes1["collision_finger_stem"]
    mount1 = boxes1["collision_finger_mount"]

    # Matches flat_al_finger_visual.glb (Z_max = 0.157 m, pad width Y = 0.021 m)
    # widened to 8 mm tip thickness (X in [0.024, 0.032] m, 48 mm open gap) to
    # account for 1 mm rubber per inner pad, with zero Z-gaps down to 0.1115 m.
    self.assertAlmostEqual(tip1.x_min, 0.024, places=6)
    self.assertAlmostEqual(tip1.x_max, 0.032, places=6)
    self.assertAlmostEqual(tip1.y_max - tip1.y_min, 0.021, places=6)
    self.assertAlmostEqual(tip1.z_max, 0.157, places=6)
    self.assertAlmostEqual(tip1.z_min, stem1.z_max, places=6)
    self.assertAlmostEqual(stem1.z_min, 0.1115, places=6)
    self.assertAlmostEqual(mount1.z_min, 0.1115, places=6)

    # Clear of gripper_body cylinder (Z_max = 0.06177 + 0.09574 / 2 = 0.10964 m).
    body_cyl = self._links["gripper_body"].find(
      "collision[@name='collision_body']"
    )
    self.assertIsNotNone(body_cyl)
    assert body_cyl is not None
    body_z = _parse_pose(body_cyl.find("pose"))[2]
    body_len = float(body_cyl.findtext("geometry/cylinder/length", default="0"))
    body_z_max = body_z + body_len / 2.0
    for box in boxes1.values():
      self.assertGreater(box.z_min, body_z_max)

    # Exact 180 deg Z-rotation mirror between finger1 and finger2.
    for name in _EXPECTED_FINGER_BOX_NAMES:
      b1, b2 = boxes1[name], boxes2[name]
      self.assertAlmostEqual(b2.x_min, -b1.x_max, places=6)
      self.assertAlmostEqual(b2.x_max, -b1.x_min, places=6)
      self.assertAlmostEqual(b2.y_min, -b1.y_max, places=6)
      self.assertAlmostEqual(b2.y_max, -b1.y_min, places=6)
      self.assertAlmostEqual(b2.z_min, b1.z_min, places=6)
      self.assertAlmostEqual(b2.z_max, b1.z_max, places=6)

  def test_no_finger_self_collision_across_full_stroke(self) -> None:
    """No collider on finger1 overlaps any collider on finger2 across joint limits."""
    boxes1 = self._finger_boxes("gripper_finger1")
    boxes2 = self._finger_boxes("gripper_finger2")
    offset1 = _parse_pose(self._links["gripper_finger1"].find("pose"))[0]
    offset2 = _parse_pose(self._links["gripper_finger2"].find("pose"))[0]
    lower1, upper1 = self._joint_limits("finger1")
    lower2, upper2 = self._joint_limits("finger2")
    self.assertAlmostEqual(lower1, lower2, places=6)
    self.assertAlmostEqual(upper1, upper2, places=6)

    for q in (lower1, (lower1 + upper1) / 2.0, upper1):
      for b1 in boxes1.values():
        w1 = b1.translated_x(offset1 - q)
        for b2 in boxes2.values():
          w2 = b2.translated_x(offset2 + q)
          self.assertFalse(
            w1.overlaps(w2),
            f"Finger self-collision at q={q}: {w1} vs {w2}",
          )

  def test_matches_grippers_yaml_opening_and_contact_depth(self) -> None:
    """Open/closed pad spacing and contact depth stay consistent with grippers.yaml."""
    with open(_GRIPPERS_YAML, encoding="utf-8") as f:
      grippers = yaml.safe_load(f)
    hande_cfg = grippers["robotiq_hande"]

    tip1 = self._finger_boxes("gripper_finger1")["collision_finger_tip"]
    tip2 = self._finger_boxes("gripper_finger2")["collision_finger_tip"]
    offset1 = _parse_pose(self._links["gripper_finger1"].find("pose"))[0]
    offset2 = _parse_pose(self._links["gripper_finger2"].find("pose"))[0]
    lower, upper = self._joint_limits("finger1")

    max_width = (tip1.x_min + offset1 - lower) - (tip2.x_max + offset2 + lower)
    min_width = (tip1.x_min + offset1 - upper) - (tip2.x_max + offset2 + upper)
    self.assertAlmostEqual(max_width, hande_cfg["max_width_m"], places=6)
    self.assertAlmostEqual(min_width, hande_cfg["min_width_m"], places=6)

    tool_frame = self._root.find("model/frame[@name='tool_frame']")
    self.assertIsNotNone(tool_frame)
    assert tool_frame is not None
    tool_z = _parse_pose(tool_frame.find("pose"))[2]
    contact_z = tool_z + hande_cfg["contact_depth_m"]
    self.assertGreater(contact_z, tip1.z_min)
    self.assertLess(contact_z, tip1.z_max)


if __name__ == "__main__":
  absltest.main()
