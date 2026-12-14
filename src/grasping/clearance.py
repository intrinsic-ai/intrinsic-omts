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

"""Finger center and pad edge clearance during jaw closing."""

import numpy as np

from src.grasping.mesh import ray_hits


def _starts_inside(hits, directions, normals):
  """True per ray whose start lies inside the closed mesh.

  The nearest hit of a ray that starts inside is where it leaves the
  solid, so that triangle faces along the ray. Using the nearest hit's
  facing, not the hit count, is unaffected by rays through shared
  edges or vertices, which `ray_hits` reports once per triangle.
  Self-intersecting meshes are not supported.
  """
  first = hits.argmin(axis=1)
  nearest = hits[np.arange(len(first)), first]
  facing = np.einsum("ij,ij->i", normals[first], directions)
  return np.isfinite(nearest) & (facing > 0)


def _finger_ray_starts(contact, inward, width, travel, offset):
  """Start points of the two fingers' closing rays, shifted by offset."""
  far = contact + inward * width
  return np.stack(
    [contact - inward * travel + offset, far + inward * travel + offset]
  )


def _pad_offsets(pad_axis, pad_width_m) -> tuple[np.ndarray, np.ndarray]:
  """Offsets of the two pad edges from the pad centre."""
  half = pad_axis * (pad_width_m / 2)
  return (half, -half)


def _pad_edges_clear(
  contact,
  inward,
  width,
  travel,
  gripper,
  corners,
  normals,
  pad_axis,
  *,
  clearance_m,
) -> bool:
  """True if the open finger body at both pad edges is outside the part.

  Only three lines per finger are checked (centre and two edges). Edges
  need only the finger body plus `clearance_m` clear, so a concave
  part may curve in front of a pad edge while the fingers close. Rays
  follow the sampled face normal; the tool x axis is its horizontal
  projection (they differ by at most max_tilt_deg).
  """
  required = min(travel - 1e-4, gripper.finger_thickness_m + clearance_m)
  directions = np.stack([inward, -inward])
  for offset in _pad_offsets(pad_axis, gripper.pad_width_m):
    starts = _finger_ray_starts(contact, inward, width, travel, offset)
    hits = ray_hits(starts, directions, corners)
    if _starts_inside(hits, directions, normals).any():
      return False
    if (hits.min(axis=1) < required).any():
      return False
  return True


def closing_path_clear(
  contact,
  inward,
  width,
  gripper,
  corners,
  normals,
  pad_axis,
  *,
  clearance_m,
) -> bool:
  """True if the finger centres and edges have the required clearance."""
  travel = (gripper.max_width_m - width) / 2 + gripper.finger_thickness_m
  if travel <= 1e-6:
    return True
  directions = np.stack([inward, -inward])
  starts = _finger_ray_starts(contact, inward, width, travel, np.zeros(3))
  hits = ray_hits(starts, directions, corners)
  if _starts_inside(hits, directions, normals).any():
    return False
  if not (hits.min(axis=1) >= travel - 1e-4).all():
    return False
  if gripper.pad_width_m > 0:
    return _pad_edges_clear(
      contact,
      inward,
      width,
      travel,
      gripper,
      corners,
      normals,
      pad_axis,
      clearance_m=clearance_m,
    )
  return True
