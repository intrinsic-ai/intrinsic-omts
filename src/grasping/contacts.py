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

"""Antipodal contact sampling and pad support on triangle meshes."""

import dataclasses

import numpy as np

from src.grasping.mesh import ray_hits


@dataclasses.dataclass(frozen=True)
class ContactSamples:
  """All contact samples in sampling order, with their filter results."""

  points: np.ndarray  # (N, 3) world m, sampled near contacts
  inward: np.ndarray  # (N, 3) unit, minus the sampled face normal
  width: np.ndarray  # (N,) m, distance to the far face (inf if none)
  opposing: np.ndarray  # (N,) cos between far normal and inward
  keep: np.ndarray  # (N,) bool, all filters passed
  bottom: float  # part min z, world m
  top: float  # part max z, world m


def sample_contacts(
  corners,
  normals,
  areas,
  gripper,
  *,
  max_tilt_deg,
  edge_margin_m,
  friction_cone_half_angle_deg,
  num_samples,
  seed,
) -> ContactSamples | None:
  """Returns contact samples, or None when no face can carry a jaw contact."""
  # Only faces whose normal is close to horizontal can carry a jaw contact.
  side = np.abs(normals[:, 2]) <= np.sin(np.radians(max_tilt_deg))
  if not side.any():
    return None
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
    distances = ray_hits(points[i : i + 64], inward[i : i + 64], corners)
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
    & (opposing >= np.cos(np.radians(friction_cone_half_angle_deg)))
    & (low >= bottom + edge_margin_m)
    & (high <= top - edge_margin_m)
  )
  if gripper.finger_reach_m:
    # The part's top must stay below the gripper between the fingers.
    keep &= top - (low + high) / 2 <= gripper.finger_reach_m
  return ContactSamples(points, inward, width, opposing, keep, bottom, top)


def supported_pad_ends(
  pose,
  width_m,
  gripper,
  span_m,
  corners,
  normals,
  *,
  friction_cone_half_angle_deg,
  contact_tolerance_m,
):
  """Count span ends, one per side of each pad, on a near-coplanar face."""
  center = pose[:3, 3] + pose[:3, 2] * gripper.contact_depth_m
  outward = np.stack((pose[:3, 0], -pose[:3, 0]))
  pad_end = pose[:3, 1] * (span_m / 2)
  open_half_gap = gripper.max_width_m / 2 + gripper.finger_thickness_m
  origins = (
    center + outward[:, None, :] * open_half_gap + np.stack((pad_end, -pad_end))
  )
  outward = np.repeat(outward, 2, axis=0)
  distances = ray_hits(origins.reshape(-1, 3), -outward, corners)
  first = distances.argmin(axis=1)
  depth = distances[np.arange(len(first)), first]
  expected_depth = open_half_gap - width_m / 2
  facing = np.einsum("ij,ij->i", normals[first], outward)
  supported = (np.abs(depth - expected_depth) <= contact_tolerance_m) & (
    facing >= np.cos(np.radians(friction_cone_half_angle_deg))
  )
  return int(np.count_nonzero(supported))
