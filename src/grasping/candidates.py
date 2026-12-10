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

"""Top-down parallel-jaw grasp candidates from a triangle mesh.

Samples surface points, casts a ray from each one straight through the part to
find the opposite contact, and keeps pairs that a top-down parallel-jaw
gripper can close on. Reachability and collisions are not checked here; the
`antipodal_mesh_plan_grasp` skill checks each candidate with the motion planner.
"""

import dataclasses

import numpy as np

MAX_TRIANGLES = 25000


@dataclasses.dataclass(frozen=True)
class GripperModel:
  """Parallel-jaw geometry that matters for choosing contacts.

  Attributes:
    min_width_m: Smallest jaw gap the fingers can close to.
    max_width_m: Jaw gap when fully open.
    contact_depth_m: Distance along the tool z axis from the tool frame to the
      point where the finger pads meet the part.
    pad_width_m: Optional horizontal pad span across the contact face,
      perpendicular to the closing direction. Zero disables pad-end checks.
    pad_overhang_m: Optional distance each pad end may overhang past the
      contact face while still counting as supported.
    finger_thickness_m: Optional physical finger body thickness behind the open
      pad contact face, checked for obstacle clearance along the jaw axis.
  """

  min_width_m: float
  max_width_m: float
  contact_depth_m: float
  pad_width_m: float = 0.0
  pad_overhang_m: float = 0.0
  finger_thickness_m: float = 0.0


@dataclasses.dataclass(frozen=True)
class Candidate:
  """A top-down grasp, expressed in the world frame.

  Attributes:
    grasp: 4x4 pose of the tool frame at the contacts, jaws open.
    pregrasp: 4x4 pose of the tool frame above `grasp`.
    width_m: Distance between the two contacts.
    supported_pad_ends: Number of supported pad ends, or None if pad checks
      were disabled.
  """

  grasp: np.ndarray
  pregrasp: np.ndarray
  width_m: float
  supported_pad_ends: int | None = None


def validate_mesh(vertices, triangles):
  """Returns the mesh as (N, 3) float and (M, 3) int arrays, or raises."""
  vertices = np.asarray(vertices, dtype=float)
  triangles = np.asarray(triangles, dtype=int)
  if vertices.ndim != 2 or vertices.shape[1] != 3:
    raise ValueError("vertices must be a list of [x, y, z] points.")
  if triangles.ndim != 2 or triangles.shape[1] != 3:
    raise ValueError("triangles must be a list of vertex index triples.")
  if not 0 < len(triangles) <= MAX_TRIANGLES:
    raise ValueError(f"Expected 1 to {MAX_TRIANGLES} triangles.")
  if triangles.min() < 0 or triangles.max() >= len(vertices):
    raise ValueError("A triangle references a missing vertex.")
  if not np.isfinite(vertices).all():
    raise ValueError("vertices must be finite.")
  corners = vertices[triangles]
  if np.any(
    np.linalg.norm(
      np.cross(corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0]),
      axis=1,
    )
    == 0
  ):
    raise ValueError("The mesh contains a degenerate triangle.")
  # GLB seams can store the same point with different vertex indices.
  _, welded = np.unique(vertices, axis=0, return_inverse=True)
  faces = welded[triangles]
  edges = np.concatenate([faces[:, [0, 1]], faces[:, [1, 2]], faces[:, [2, 0]]])
  _, counts = np.unique(np.sort(edges, axis=1), axis=0, return_counts=True)
  # Every edge must occur exactly twice, once in each direction.
  if np.any(counts != 2) or len(np.unique(edges, axis=0)) != len(edges):
    raise ValueError("The mesh must be closed with outward-facing triangles.")
  volume = np.einsum(
    "ij,ij->i", corners[:, 0], np.cross(corners[:, 1], corners[:, 2])
  ).sum()
  if volume <= 0:
    raise ValueError("The mesh must be closed with outward-facing triangles.")
  return vertices, triangles


def _ray_hits(origins, directions, corners):
  """Möller-Trumbore distances (rays x triangles); inf where there is no hit."""
  edge1 = corners[:, 1] - corners[:, 0]
  edge2 = corners[:, 2] - corners[:, 0]
  h = np.cross(directions[:, None, :], edge2[None])
  det = np.einsum("tk,rtk->rt", edge1, h)
  with np.errstate(divide="ignore", invalid="ignore"):
    inv = 1.0 / det
    s = origins[:, None, :] - corners[None, :, 0]
    u = np.einsum("rtk,rtk->rt", s, h) * inv
    q = np.cross(s, edge1[None])
    v = np.einsum("rk,rtk->rt", directions, q) * inv
    t = np.einsum("tk,rtk->rt", edge2, q) * inv
    hit = (
      (np.abs(det) > 1e-12) & (u >= 0) & (v >= 0) & (u + v <= 1) & (t > 1e-6)
    )
  return np.where(hit, t, np.inf)


def top_down_grasps(
  vertices,
  triangles,
  world_t_object,
  gripper,
  *,
  pregrasp_distance_m=0.1,
  max_tilt_deg=10.0,
  edge_margin_m=0.005,
  friction_cone_deg=15.0,
  num_samples=4000,
  max_candidates=20,
  preferred_jaw_axis=(1.0, 0.0, 0.0),
  seed=42,
  pad_width_m=None,
  pad_overhang_m=None,
):
  """Returns grasp candidates in the world frame, best first.

  Grasps rank by the number of supported pad ends, then proximity to the
  part's center (its horizontal centroid and vertical mid-height), then
  opposing contact normals.

  Args:
    vertices: (N, 3) mesh vertices in the object frame.
    triangles: (M, 3) vertex indices, closed and outward facing.
    world_t_object: 4x4 pose of the object in the world.
    gripper: Jaw geometry.
    pregrasp_distance_m: Height of the pregrasp above the grasp.
    max_tilt_deg: Largest angle between a contact face's normal and the
      horizontal plane, which also absorbs tilt in `world_t_object`.
    edge_margin_m: Smallest height between either contact and the part's
      lowest or highest point.
    friction_cone_deg: Largest angle between the jaw axis and either normal.
    num_samples: Surface points to sample.
    max_candidates: Maximum number of distinct candidates to return.
    preferred_jaw_axis: World direction the tool x axis should be near, such as
      the current tool x axis, to avoid unnecessary wrist rotation.
    seed: Random seed, so planning is repeatable.
    pad_width_m: Optional override for `gripper.pad_width_m`. Set to zero to
      rank point contacts only.
    pad_overhang_m: Optional override for `gripper.pad_overhang_m`.
  """
  if pad_width_m is None:
    pad_width_m = gripper.pad_width_m
  if pad_overhang_m is None:
    pad_overhang_m = gripper.pad_overhang_m
  if not np.isfinite(pad_width_m) or pad_width_m < 0:
    raise ValueError("pad_width_m must be finite and nonnegative.")
  if not np.isfinite(pad_overhang_m) or pad_overhang_m < 0:
    raise ValueError("pad_overhang_m must be finite and nonnegative.")
  if (
    not np.isfinite(gripper.finger_thickness_m)
    or gripper.finger_thickness_m < 0
  ):
    raise ValueError("finger_thickness_m must be finite and nonnegative.")
  # Support is checked at both ends of the span that must stay on the face.
  supported_span_m = max(pad_width_m - 2 * pad_overhang_m, 0.0)
  rotation, translation = world_t_object[:3, :3], world_t_object[:3, 3]
  corners = vertices[triangles] @ rotation.T + translation
  normals = np.cross(
    corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0]
  )
  areas = np.linalg.norm(normals, axis=1)
  normals /= np.where(areas > 0, areas, 1.0)[:, None]

  # Only faces whose normal is close to horizontal can carry a jaw contact.
  side = np.abs(normals[:, 2]) <= np.sin(np.radians(max_tilt_deg))
  if not side.any():
    return []
  rng = np.random.default_rng(seed)
  weights = np.where(side, areas, 0.0)
  faces = rng.choice(len(corners), size=num_samples, p=weights / weights.sum())
  a, b = rng.random((2, num_samples))
  flip = a + b > 1
  a, b = np.where(flip, 1 - a, a), np.where(flip, 1 - b, b)
  points = (
    corners[faces, 0]
    + a[:, None] * (corners[faces, 1] - corners[faces, 0])
    + b[:, None] * (corners[faces, 2] - corners[faces, 0])
  )
  inward = -normals[faces]

  first = np.empty(num_samples, dtype=int)
  width = np.empty(num_samples)
  for i in range(0, num_samples, 64):
    distances = _ray_hits(points[i : i + 64], inward[i : i + 64], corners)
    nearest = np.argmin(distances, axis=1)
    first[i : i + 64] = nearest
    width[i : i + 64] = distances[np.arange(len(nearest)), nearest]
  # The far face of a good pair faces along the ray, away from the near face.
  opposing = np.einsum("ij,ij->i", normals[first], inward)
  # Keep both contacts away from the part's top and bottom edges.
  bottom, top = corners[..., 2].min(), corners[..., 2].max()
  far_z = points[:, 2] + inward[:, 2] * np.where(np.isfinite(width), width, 0)
  low = np.minimum(points[:, 2], far_z)
  high = np.maximum(points[:, 2], far_z)
  keep = (
    np.isfinite(width)
    & (width >= gripper.min_width_m)
    & (width <= gripper.max_width_m)
    & (opposing >= np.cos(np.radians(friction_cone_deg)))
    & (low >= bottom + edge_margin_m)
    & (high <= top - edge_margin_m)
  )

  center = corners.reshape(-1, 3).mean(axis=0)
  center[2] = (bottom + top) / 2
  centers = points + inward * width[:, None] / 2
  offset = np.linalg.norm(centers - center, axis=1)
  order = np.lexsort((-opposing, offset))
  preferred = np.asarray(preferred_jaw_axis, dtype=float)

  candidates, seen = [], set()
  partial = {}
  for rank, i in enumerate(order[keep[order]]):
    axis = np.array([inward[i, 0], inward[i, 1], 0.0])
    axis /= np.linalg.norm(axis)
    if axis @ preferred < 0:
      axis = -axis
    yaw = round(np.degrees(np.arctan2(axis[1], axis[0])) / 10) % 36
    key = (*np.round(centers[i] / 0.002).astype(int), yaw)
    if key in seen:
      continue
    down = np.array([0.0, 0.0, -1.0])
    pad_axis = np.cross(down, axis)
    if not _closing_path_clear(
      points[i], inward[i], width[i], gripper, corners, pad_axis, pad_width_m
    ):
      continue
    grasp = np.eye(4)
    grasp[:3, :3] = np.column_stack([axis, pad_axis, down])
    grasp[:3, 3] = centers[i] - gripper.contact_depth_m * down
    pregrasp = grasp.copy()
    pregrasp[2, 3] += pregrasp_distance_m
    jaw_width = float(width[i])
    supported = None
    if pad_width_m:
      supported = _supported_pad_ends(
        grasp,
        jaw_width,
        gripper,
        supported_span_m,
        corners,
        normals,
        friction_cone_deg,
      )
    candidate = Candidate(grasp, pregrasp, jaw_width, supported)
    if supported is not None and supported < 4:
      previous = partial.get(key)
      if previous is None or supported > previous[0]:
        partial[key] = (supported, rank, candidate)
      continue
    seen.add(key)
    partial.pop(key, None)
    candidates.append(candidate)
    if len(candidates) == max_candidates:
      return candidates
  fallback = sorted(partial.values(), key=lambda entry: (-entry[0], entry[1]))
  candidates.extend(
    entry[2] for entry in fallback[: max_candidates - len(candidates)]
  )
  return candidates


def _supported_pad_ends(
  pose, width_m, gripper, span_m, corners, normals, friction_cone_deg
):
  """Count span ends, one per side of each pad, on a near-coplanar face."""
  center = pose[:3, 3] + pose[:3, 2] * gripper.contact_depth_m
  outward = np.stack((pose[:3, 0], -pose[:3, 0]))
  pad_end = pose[:3, 1] * (span_m / 2)
  start_half_gap = gripper.max_width_m / 2 + gripper.finger_thickness_m
  origins = (
    center
    + outward[:, None, :] * start_half_gap
    + np.stack((pad_end, -pad_end))
  )
  outward = np.repeat(outward, 2, axis=0)
  distances = _ray_hits(origins.reshape(-1, 3), -outward, corners)
  first = distances.argmin(axis=1)
  depth = distances[np.arange(len(first)), first]
  expected_depth = start_half_gap - width_m / 2
  contact_tolerance_m = 0.002
  facing = np.einsum("ij,ij->i", normals[first], outward)
  supported = (np.abs(depth - expected_depth) <= contact_tolerance_m) & (
    facing >= np.cos(np.radians(friction_cone_deg))
  )
  return int(np.count_nonzero(supported))


def _closing_path_clear(
  contact, inward, width, gripper, corners, pad_axis=None, pad_width_m=0.0
):
  """True if each open finger clears the part and can close to its contact.

  The fingertips start `max_width_m` apart, centered on the contacts, and
  close along the jaw axis. When `finger_thickness_m` is set, the clearance
  ray begins behind the open pad face so the finger body clears protrusions.
  At pad center (`offset = 0`), the full closing path up to the contact must
  be clear. At the outer pad edges (`±pad_width_m / 2`), the open finger body
  (plus a small approach clearance) must remain outside the part while still
  allowing concave workpiece curvature during closing.
  """
  travel = (gripper.max_width_m - width) / 2 + gripper.finger_thickness_m
  if travel <= 1e-6:
    return True
  far = contact + inward * width
  offsets = [np.zeros(3)]
  if pad_width_m > 0 and pad_axis is not None:
    half_pad = pad_axis * (pad_width_m / 2)
    offsets.extend([half_pad, -half_pad])
  starts = np.concatenate(
    [
      np.stack([contact - inward * travel + off, far + inward * travel + off])
      for off in offsets
    ]
  )
  directions = np.tile(np.stack([inward, -inward]), (len(offsets), 1))
  all_hits = _ray_hits(starts, directions, corners)
  # On a closed mesh, an odd finite hit count means the ray starts inside it.
  if np.any(np.isfinite(all_hits).sum(axis=1) % 2 == 1):
    return False
  nearest = all_hits.min(axis=1)
  center_required = travel - 1e-4
  if not (nearest[:2] >= center_required).all():
    return False
  if len(nearest) > 2:
    edge_required = min(center_required, gripper.finger_thickness_m + 0.002)
    if not (nearest[2:] >= edge_required).all():
      return False
  return True
