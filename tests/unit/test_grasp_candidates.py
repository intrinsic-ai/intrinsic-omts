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

"""Tests for top-down mesh grasp candidates."""

import dataclasses
import math

import numpy as np
from absl.testing import absltest

from src.grasping import candidates, clearance, params
from src.grasping import mesh as mesh_lib

# Outward-facing triangles of the unit cube [0, 1]^3.
_CUBE_TRIANGLES = (
  (0, 2, 1),
  (0, 3, 2),
  (4, 5, 6),
  (4, 6, 7),
  (0, 1, 5),
  (0, 5, 4),
  (1, 2, 6),
  (1, 6, 5),
  (2, 3, 7),
  (2, 7, 6),
  (3, 0, 4),
  (3, 4, 7),
)


def _boxes(*boxes):
  """Returns (vertices, triangles) for boxes given as (min corner, size)."""
  vertices, triangles = [], []
  for low, size in boxes:
    base = len(vertices)
    for x, y, z in (
      (0, 0, 0),
      (1, 0, 0),
      (1, 1, 0),
      (0, 1, 0),
      (0, 0, 1),
      (1, 0, 1),
      (1, 1, 1),
      (0, 1, 1),
    ):
      vertices.append([low[i] + (x, y, z)[i] * size[i] for i in range(3)])
    triangles.extend([base + i for i in tri] for tri in _CUBE_TRIANGLES)
  return candidates.validate_mesh(vertices, triangles)


# Hand-E gap and pad dimensions, with finger thickness left at its default.
_GRIPPER = candidates.GripperModel(
  min_width_m=0.01,
  max_width_m=0.06,
  contact_depth_m=0.022,
  pad_width_m=0.020,
  pad_overhang_m=0.005,
)

_PAD_EDGE_GRIPPER = candidates.GripperModel(
  0.010,
  0.060,
  0.034,
  pad_width_m=0.020,
  pad_overhang_m=0.005,
  finger_thickness_m=0.015,
)

_BAR_WITH_DEEP_EARS = (
  ((-0.040, -0.018, -0.012), (0.080, 0.036, 0.024)),
  ((-0.016, 0.019, -0.012), (0.008, 0.012, 0.024)),
  ((0.008, 0.019, -0.012), (0.008, 0.012, 0.024)),
)


def _centered_box(size):
  return _boxes(([-s / 2 for s in size], size))


class TopDownGraspsTest(absltest.TestCase):
  def test_full_pad_support_ranks_ahead_of_a_more_central_grasp(self):
    vertices, triangles = _boxes(
      # Narrower than the 10 mm span that must stay on the face.
      ((-0.020, -0.004, -0.015), (0.040, 0.008, 0.030)),
      ((0.070, -0.025, -0.015), (0.040, 0.050, 0.030)),
      # Too thin to grasp; it balances the wide box, so the centroid is at x = 0.
      ((-5 / 9 - 0.009, -0.009, -0.015), (0.018, 0.018, 0.030)),
    )
    gripper = candidates.GripperModel(
      0.020, 0.060, 0.022, pad_width_m=0.020, pad_overhang_m=0.005
    )
    point_contacts = candidates.top_down_grasps(
      vertices,
      triangles,
      np.eye(4),
      dataclasses.replace(gripper, pad_width_m=0.0),
    )
    pad_contacts = candidates.top_down_grasps(
      vertices, triangles, np.eye(4), gripper
    )

    self.assertAlmostEqual(point_contacts[0].grasp[0, 3], 0.0)
    self.assertGreater(pad_contacts[0].grasp[0, 3], 0.070)

  def test_partial_pad_contact_prefers_more_supported_ends(self):
    gripper = candidates.GripperModel(
      0.020, 0.060, 0.022, pad_width_m=0.020, pad_overhang_m=0.005
    )
    vertices, triangles = _centered_box((0.040, 0.012, 0.030))
    point_contacts = candidates.top_down_grasps(
      vertices,
      triangles,
      np.eye(4),
      dataclasses.replace(gripper, pad_width_m=0.0),
    )
    fallback = candidates.top_down_grasps(
      vertices,
      triangles,
      np.eye(4),
      dataclasses.replace(gripper, pad_overhang_m=0.0),
    )

    self.assertNotEmpty(fallback)
    self.assertLess(abs(point_contacts[0].grasp[1, 3]), 0.001)
    # A 12 mm face cannot support a 20 mm pad at both ends. Offsetting the
    # grasp by at least 4 mm does bring one end of each pad onto the face.
    self.assertBetween(abs(fallback[0].grasp[1, 3]), 0.004, 0.006)

  def test_pads_may_overhang_a_face_by_the_allowed_margin(self):
    gripper = candidates.GripperModel(
      0.020, 0.060, 0.022, pad_width_m=0.020, pad_overhang_m=0.005
    )
    vertices, triangles = _centered_box((0.040, 0.012, 0.030))

    # The 20 mm pad overhangs the 12 mm face by 4 mm per side, within 5 mm.
    found = candidates.top_down_grasps(vertices, triangles, np.eye(4), gripper)
    self.assertNotEmpty(found)
    self.assertEqual(found[0].supported_pad_ends, 4)
    self.assertLess(abs(found[0].grasp[1, 3]), 0.001)
    # A 3 mm allowance is not enough on either side.
    strict = candidates.top_down_grasps(
      vertices,
      triangles,
      np.eye(4),
      dataclasses.replace(gripper, pad_overhang_m=0.003),
    )
    self.assertLess(strict[0].supported_pad_ends, 4)
    with self.assertRaisesRegex(ValueError, "pad_overhang_m"):
      candidates.top_down_grasps(
        vertices,
        triangles,
        np.eye(4),
        dataclasses.replace(gripper, pad_overhang_m=-0.001),
      )

  def test_rejects_nonfinite_pad_geometry(self):
    vertices, triangles = _centered_box((0.040, 0.012, 0.030))
    for field in ("pad_width_m", "pad_overhang_m"):
      with self.subTest(field=field), self.assertRaisesRegex(ValueError, field):
        candidates.top_down_grasps(
          vertices,
          triangles,
          np.eye(4),
          dataclasses.replace(_GRIPPER, **{field: float("nan")}),
        )

  def test_finger_thickness_avoids_protrusion_behind_open_pad(self):
    vertices, triangles = _boxes(
      ((-0.030, -0.045, -0.012), (0.060, 0.020, 0.024)),
      ((-0.030, 0.005, -0.012), (0.018, 0.018, 0.024)),
    )
    thin = candidates.GripperModel(0.010, 0.060, 0.028, pad_width_m=0.026)
    thick = dataclasses.replace(thin, finger_thickness_m=0.015)

    thin_candidates = candidates.top_down_grasps(
      vertices, triangles, np.eye(4), thin
    )
    thick_candidates = candidates.top_down_grasps(
      vertices, triangles, np.eye(4), thick
    )

    self.assertLess(thin_candidates[0].grasp[0, 3], 0)
    self.assertGreater(thick_candidates[0].grasp[0, 3], 0)

  def test_starts_inside_uses_the_nearest_hit_facing(self):
    vertices, triangles = _boxes(((0, 0, 0), (1, 1, 1)))
    corners = vertices[triangles]
    normals = np.cross(
      corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0]
    )
    starts = np.array(
      [[0.5, 0.5, 0.5], [0.3, 0.41, 0.57], [-0.5, 0.5, 0.5], [2, 0.5, 0.5]]
    )
    directions = np.repeat([[1.0, 0.0, 0.0]], len(starts), axis=0)
    hits = mesh_lib.ray_hits(starts, directions, corners)

    # The first ray leaves through the face diagonal, hitting two triangles.
    self.assertEqual(np.count_nonzero(np.isfinite(hits[0])), 2)
    np.testing.assert_array_equal(
      clearance._starts_inside(hits, directions, normals),
      [True, True, False, False],
    )

  def test_concave_pad_edge_allows_closing_when_open_finger_clears(self):
    mesh = _boxes(
      ((-0.014, -0.018, -0.012), (0.028, 0.036, 0.024)),
      ((-0.016, 0.019, -0.012), (0.008, 0.002, 0.024)),
      ((0.008, 0.019, -0.012), (0.008, 0.002, 0.024)),
    )

    found = candidates.top_down_grasps(*mesh, np.eye(4), _PAD_EDGE_GRIPPER)

    self.assertNotEmpty(found)
    self.assertLess(abs(found[0].grasp[0, 3]), 0.006)

  def test_pad_edge_blocks_a_protrusion_the_pad_centre_misses(self):
    found = candidates.top_down_grasps(
      *_boxes(*_BAR_WITH_DEEP_EARS), np.eye(4), _PAD_EDGE_GRIPPER
    )

    self.assertNotEmpty(found)
    self.assertGreater(min(abs(c.grasp[0, 3]) for c in found), 0.010)

  def test_zero_pad_width_checks_the_centre_only(self):
    found = candidates.top_down_grasps(
      *_boxes(*_BAR_WITH_DEEP_EARS),
      np.eye(4),
      dataclasses.replace(_PAD_EDGE_GRIPPER, pad_width_m=0.0),
    )

    self.assertNotEmpty(found)
    self.assertLess(min(abs(c.grasp[0, 3]) for c in found), 0.010)

  def test_edge_threshold_is_capped_by_the_closing_travel(self):
    width = 0.059
    vertices, triangles = _centered_box((width, 0.040, 0.024))
    corners = vertices[triangles]
    normals = np.cross(
      corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0]
    )

    # Both pad edges first hit the flat contact face at 15.5 mm of travel.
    # The uncapped 17 mm requirement would reject this unobstructed grasp.
    self.assertTrue(
      clearance.closing_path_clear(
        np.array([-width / 2, 0.0, 0.0]),
        np.array([1.0, 0.0, 0.0]),
        width,
        _PAD_EDGE_GRIPPER,
        corners,
        normals,
        pad_axis=np.array([0.0, 1.0, 0.0]),
        clearance_m=0.002,
      )
    )

  def test_rejects_invalid_finger_thickness(self):
    vertices, triangles = _centered_box((0.040, 0.012, 0.030))
    for thickness in (-0.001, float("nan"), float("inf")):
      with (
        self.subTest(thickness=thickness),
        self.assertRaisesRegex(
          ValueError, "finger_thickness_m must be finite and nonnegative."
        ),
      ):
        candidates.top_down_grasps(
          vertices,
          triangles,
          np.eye(4),
          dataclasses.replace(_GRIPPER, finger_thickness_m=thickness),
        )

  def test_box_is_grasped_across_its_narrow_side(self):
    found = candidates.top_down_grasps(
      *_centered_box((0.04, 0.1, 0.03)),
      np.eye(4),
      _GRIPPER,
      pregrasp_distance_m=0.1,
    )

    self.assertNotEmpty(found)
    best = found[0]
    self.assertAlmostEqual(best.width_m, 0.04, places=6)
    # Tool z points down, the jaws close along world x.
    np.testing.assert_allclose(best.grasp[:3, 2], [0, 0, -1], atol=1e-9)
    self.assertAlmostEqual(abs(best.grasp[0, 0]), 1.0, places=6)
    # The contacts are `contact_depth_m` below the tool frame, near the center.
    contact_center = best.grasp[:3, 3] + 0.022 * best.grasp[:3, 2]
    self.assertLess(np.linalg.norm(contact_center[:2]), 0.01)
    np.testing.assert_allclose(
      best.pregrasp[:3, 3], best.grasp[:3, 3] + [0, 0, 0.1], atol=1e-9
    )

  def test_contacts_keep_the_edge_margin_and_prefer_mid_height(self):
    # The box spans z from -15 to 15 mm.
    found = candidates.top_down_grasps(
      *_centered_box((0.04, 0.1, 0.03)),
      np.eye(4),
      _GRIPPER,
      edge_margin_m=0.01,
    )

    self.assertNotEmpty(found)
    contact_z = [c.grasp[2, 3] - _GRIPPER.contact_depth_m for c in found]
    self.assertBetween(min(contact_z), -0.005, 0.005)
    self.assertBetween(max(contact_z), -0.005, 0.005)
    self.assertLess(abs(contact_z[0]), 0.002)

  def test_tall_parts_are_gripped_within_the_finger_reach(self):
    gripper = dataclasses.replace(_GRIPPER, finger_reach_m=0.030)
    found = candidates.top_down_grasps(
      *_centered_box((0.04, 0.1, 0.1)), np.eye(4), gripper
    )

    self.assertNotEmpty(found)
    for candidate in found:
      contact_z = candidate.grasp[2, 3] - gripper.contact_depth_m
      self.assertGreaterEqual(contact_z, 0.05 - 0.030 - 1e-9)

  def test_part_lower_than_both_edge_margins_has_no_grasp(self):
    self.assertEmpty(
      candidates.top_down_grasps(
        *_centered_box((0.04, 0.1, 0.03)),
        np.eye(4),
        _GRIPPER,
        edge_margin_m=0.016,
      )
    )

  def test_object_pose_is_applied(self):
    yaw = math.radians(90)
    world_t_object = np.eye(4)
    world_t_object[:3, :3] = [
      [math.cos(yaw), -math.sin(yaw), 0],
      [math.sin(yaw), math.cos(yaw), 0],
      [0, 0, 1],
    ]
    world_t_object[:3, 3] = [0.3, 0.2, 0.7]

    best = candidates.top_down_grasps(
      *_centered_box((0.04, 0.1, 0.03)), world_t_object, _GRIPPER
    )[0]

    # The narrow side now spans world y.
    self.assertAlmostEqual(abs(best.grasp[1, 0]), 1.0, places=6)
    self.assertLess(np.linalg.norm(best.grasp[:2, 3] - [0.3, 0.2]), 0.01)

  def test_jaws_prefer_the_given_direction(self):
    found = candidates.top_down_grasps(
      *_centered_box((0.04, 0.1, 0.03)),
      np.eye(4),
      _GRIPPER,
      preferred_jaw_axis=(-1.0, 0.0, 0.0),
    )

    self.assertTrue(all(c.grasp[0, 0] < 0 for c in found))

  def test_part_wider_than_the_open_jaws_has_no_grasp(self):
    self.assertEmpty(
      candidates.top_down_grasps(
        *_centered_box((0.08, 0.1, 0.03)), np.eye(4), _GRIPPER
      )
    )

  def test_small_pose_estimate_tilt_keeps_the_grasps(self):
    # A few degrees of perception error tilts the gripped faces.
    tilt = math.radians(3)
    world_t_object = np.eye(4)
    world_t_object[:3, :3] = [
      [math.cos(tilt), 0, math.sin(tilt)],
      [0, 1, 0],
      [-math.sin(tilt), 0, math.cos(tilt)],
    ]

    self.assertNotEmpty(
      candidates.top_down_grasps(
        *_centered_box((0.04, 0.1, 0.03)), world_t_object, _GRIPPER
      )
    )

  def test_tilted_side_faces_have_no_top_down_grasp(self):
    tilt = math.radians(20)
    world_t_object = np.eye(4)
    world_t_object[:3, :3] = [
      [math.cos(tilt), 0, math.sin(tilt)],
      [0, 1, 0],
      [-math.sin(tilt), 0, math.cos(tilt)],
    ]

    self.assertEmpty(
      candidates.top_down_grasps(
        *_centered_box((0.04, 0.1, 0.03)),
        world_t_object,
        _GRIPPER,
        max_tilt_deg=2.0,
      )
    )

  def test_part_in_a_closing_finger_path_blocks_the_grasp(self):
    plate = ((-0.006, -0.05, 0.0), (0.012, 0.1, 0.03))
    # Too thin to be grasped itself, but in the +x finger's path.
    wall = ((0.015, -0.05, 0.0), (0.005, 0.1, 0.03))

    self.assertNotEmpty(
      candidates.top_down_grasps(*_boxes(plate), np.eye(4), _GRIPPER)
    )
    self.assertEmpty(
      candidates.top_down_grasps(*_boxes(plate, wall), np.eye(4), _GRIPPER)
    )

  def test_planning_is_repeatable(self):
    mesh = _centered_box((0.04, 0.1, 0.03))
    first = candidates.top_down_grasps(*mesh, np.eye(4), _GRIPPER)
    second = candidates.top_down_grasps(*mesh, np.eye(4), _GRIPPER)

    self.assertEqual(len(first), len(second))
    for a, b in zip(first, second, strict=True):
      np.testing.assert_array_equal(a.grasp, b.grasp)

  def test_triangle_density_does_not_move_the_preferred_center(self):
    # Splitting one end face into many triangles leaves the part unchanged.
    vertices, triangles = _centered_box((0.04, 0.10, 0.03))
    on_end = (vertices[triangles][..., 1] > 0.0499).all(axis=1)
    corners = vertices[triangles[on_end]]
    for _ in range(4):
      a, b, c = np.moveaxis(corners, 1, 0)
      middle = (a + b + c) / 3
      corners = np.concatenate(
        [
          np.stack(t, 1)
          for t in ((a, b, middle), (b, c, middle), (c, a, middle))
        ]
      )
    dense = np.concatenate([vertices[triangles[~on_end]], corners])

    np.testing.assert_allclose(
      mesh_lib.volume_centroid(dense + 0.5), [0.5, 0.5, 0.5], atol=1e-9
    )

  def test_half_turn_duplicates_are_dropped(self):
    # The jaw axis is perpendicular to the preferred one, so either sign of it
    # is equally good; both describe the same grasp with the jaws swapped.
    for dedup_yaw_deg in (10.0, 12.0, 14.0, 40.0):
      with self.subTest(dedup_yaw_deg=dedup_yaw_deg):
        found = candidates.top_down_grasps(
          *_centered_box((0.1, 0.04, 0.03)),
          np.eye(4),
          _GRIPPER,
          search=candidates.SearchParams(dedup_yaw_deg=dedup_yaw_deg),
        )

        self.assertNotEmpty(found)
        centers = {
          tuple(np.round(c.grasp[:3, 3] / 0.002).astype(int)) for c in found
        }
        self.assertLen(centers, len(found))


class ValidateMeshTest(absltest.TestCase):
  def test_rejects_an_open_mesh(self):
    vertices, triangles = _centered_box((0.04, 0.1, 0.03))
    with self.assertRaisesRegex(ValueError, "closed"):
      candidates.validate_mesh(vertices, np.delete(triangles, [2, 3], axis=0))

  def test_rejects_inconsistent_winding(self):
    vertices, triangles = _centered_box((0.04, 0.1, 0.03))
    triangles[4] = triangles[4, ::-1]
    with self.assertRaisesRegex(ValueError, "outward"):
      candidates.validate_mesh(vertices, triangles)

  def test_rejects_a_nonmanifold_edge(self):
    vertices, triangles = _centered_box((0.04, 0.1, 0.03))
    with self.assertRaisesRegex(ValueError, "closed"):
      candidates.validate_mesh(vertices, np.vstack([triangles, triangles[0]]))

  def test_rejects_a_degenerate_triangle(self):
    vertices, triangles = _centered_box((0.04, 0.1, 0.03))
    with self.assertRaisesRegex(ValueError, "degenerate"):
      candidates.validate_mesh(vertices, np.vstack([triangles, [0, 0, 1]]))

  def test_accepts_duplicated_vertices_at_mesh_seams(self):
    vertices, triangles = _centered_box((0.04, 0.1, 0.03))
    split_vertices = vertices[triangles].reshape(-1, 3)
    split_triangles = np.arange(len(split_vertices)).reshape(-1, 3)

    actual_vertices, actual_triangles = candidates.validate_mesh(
      split_vertices, split_triangles
    )

    np.testing.assert_array_equal(actual_vertices, split_vertices)
    np.testing.assert_array_equal(actual_triangles, split_triangles)

  def test_rejects_inward_facing_triangles(self):
    vertices, triangles = _centered_box((0.04, 0.1, 0.03))
    with self.assertRaisesRegex(ValueError, "outward"):
      candidates.validate_mesh(vertices, triangles[:, ::-1])

  def test_search_params_reject_out_of_contract_values(self):
    for name, value in (
      ("num_samples", 0),
      ("num_samples", 20001),
      ("num_samples", True),
      ("num_samples", 1.5),
      ("seed", -1),
      ("friction_cone_half_angle_deg", 0),
      ("friction_cone_half_angle_deg", 90),
      ("friction_cone_half_angle_deg", float("nan")),
      ("dedup_yaw_deg", 0),
    ):
      with (
        self.subTest(name=name, value=value),
        self.assertRaisesRegex(ValueError, name),
      ):
        candidates.SearchParams(**{name: value})
    self.assertEqual(candidates.SearchParams(seed=0).seed, 0)

  def test_search_params_defaults(self):
    expected = {
      "num_samples": 4000,
      "max_candidates": 20,
      "seed": 42,
      "max_triangles": 25000,
      "friction_cone_half_angle_deg": 15.0,
      "pad_contact_tolerance_m": 0.002,
      "pad_edge_approach_clearance_m": 0.002,
      "dedup_position_m": 0.002,
      "dedup_yaw_deg": 10.0,
    }
    defaults = candidates.SearchParams()
    self.assertEqual(
      {name: getattr(defaults, name) for name in params.SEARCH_FIELDS},
      expected,
    )

  def test_rejects_more_triangles_than_the_limit(self):
    vertices, triangles = _centered_box((0.04, 0.1, 0.03))
    with self.assertRaisesRegex(ValueError, "triangles"):
      candidates.validate_mesh(vertices, triangles, max_triangles=11)

  def test_max_candidates_limits_the_result(self):
    found = candidates.top_down_grasps(
      *_centered_box((0.04, 0.1, 0.03)),
      np.eye(4),
      _GRIPPER,
      search=candidates.SearchParams(max_candidates=3),
    )

    self.assertNotEmpty(found)
    self.assertLessEqual(len(found), 3)


if __name__ == "__main__":
  absltest.main()
