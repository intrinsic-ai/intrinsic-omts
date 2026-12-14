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

from src.grasping import mesh
from src.grasping.clearance import closing_path_clear
from src.grasping.contacts import sample_contacts, supported_pad_ends
from src.grasping.mesh import validate_mesh
from src.grasping.params import (
  FULL_PAD_SUPPORT,
  MAX_TRIANGLES,
  GripperModel,
  SearchParams,
)

__all__ = [
  "Candidate",
  "GripperModel",
  "MAX_TRIANGLES",
  "SearchParams",
  "top_down_grasps",
  "validate_mesh",
]

# Keep the existing direct ray-intersection test's private import working.
_ray_hits = mesh.ray_hits

_DEFAULT_SEARCH = SearchParams()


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


def top_down_grasps(
  vertices,
  triangles,
  world_t_object,
  gripper,
  *,
  pregrasp_distance_m=0.1,
  max_tilt_deg=10.0,
  edge_margin_m=0.005,
  preferred_jaw_axis=(1.0, 0.0, 0.0),
  search=_DEFAULT_SEARCH,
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
    preferred_jaw_axis: World direction the tool x axis should be near, such as
      the current tool x axis, to avoid unnecessary wrist rotation.
    search: Sampling, filtering and deduplication parameters.
  """
  return _grasps_along(
    np.eye(3),
    vertices,
    triangles,
    world_t_object,
    gripper,
    pregrasp_distance_m=pregrasp_distance_m,
    max_tilt_deg=max_tilt_deg,
    edge_margin_m=edge_margin_m,
    preferred_jaw_axis=preferred_jaw_axis,
    search=search,
  )


def _grasps_along(
  world_r_approach,
  vertices,
  triangles,
  world_t_object,
  gripper,
  *,
  pregrasp_distance_m,
  max_tilt_deg,
  edge_margin_m,
  preferred_jaw_axis,
  search,
):
  """Approach is along -z of world_r_approach; only top-down (identity) is
  exposed.

  Takes the other arguments of `top_down_grasps`, in which "horizontal",
  "height" and "vertical" then refer to the approach frame.
  """
  # Plan in the approach frame, where the approach is top-down.
  approach_t_object = np.eye(4)
  approach_t_object[:3, :3] = world_r_approach.T @ world_t_object[:3, :3]
  approach_t_object[:3, 3] = world_r_approach.T @ world_t_object[:3, 3]
  preferred = world_r_approach.T @ np.asarray(preferred_jaw_axis, dtype=float)

  def to_world(approach_t_tool):
    world_t_tool = np.eye(4)
    world_t_tool[:3, :3] = world_r_approach @ approach_t_tool[:3, :3]
    world_t_tool[:3, 3] = world_r_approach @ approach_t_tool[:3, 3]
    return world_t_tool

  pad_width_m = gripper.pad_width_m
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
  corners, normals, areas = mesh.world_triangles(
    vertices, triangles, approach_t_object
  )
  samples = sample_contacts(
    corners,
    normals,
    areas,
    gripper,
    max_tilt_deg=max_tilt_deg,
    edge_margin_m=edge_margin_m,
    friction_cone_half_angle_deg=search.friction_cone_half_angle_deg,
    num_samples=search.num_samples,
    seed=search.seed,
  )
  if samples is None:
    return []
  points, inward, width = samples.points, samples.inward, samples.width

  center = corners.reshape(-1, 3).mean(axis=0)
  center[2] = (samples.bottom + samples.top) / 2
  centers = points + inward * width[:, None] / 2
  offset = np.linalg.norm(centers - center, axis=1)
  order = np.lexsort((-samples.opposing, offset))
  down = np.array([0.0, 0.0, -1.0])

  candidates, seen = [], set()
  partial = {}
  for rank, i in enumerate(order[samples.keep[order]]):
    axis = np.array([inward[i, 0], inward[i, 1], 0.0])
    axis /= np.linalg.norm(axis)
    if axis @ preferred < 0:
      axis = -axis
    yaw_deg = np.degrees(np.arctan2(axis[1], axis[0]))
    key = (
      *np.round(centers[i] / search.dedup_position_m).astype(int),
      round(yaw_deg / search.dedup_yaw_deg)
      % max(1, round(360 / search.dedup_yaw_deg)),
    )
    if key in seen:
      continue
    pad_axis = np.cross(down, axis)
    if not closing_path_clear(
      points[i],
      inward[i],
      width[i],
      gripper,
      corners,
      normals,
      pad_axis,
      clearance_m=search.pad_edge_approach_clearance_m,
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
      supported = supported_pad_ends(
        grasp,
        jaw_width,
        gripper,
        supported_span_m,
        corners,
        normals,
        friction_cone_half_angle_deg=search.friction_cone_half_angle_deg,
        contact_tolerance_m=search.pad_contact_tolerance_m,
      )
    candidate = Candidate(
      to_world(grasp), to_world(pregrasp), jaw_width, supported
    )
    if supported is not None and supported < FULL_PAD_SUPPORT:
      previous = partial.get(key)
      if previous is None or supported > previous[0]:
        partial[key] = (supported, rank, candidate)
      continue
    seen.add(key)
    partial.pop(key, None)
    candidates.append(candidate)
    if len(candidates) == search.max_candidates:
      return candidates
  fallback = sorted(partial.values(), key=lambda entry: (-entry[0], entry[1]))
  candidates.extend(
    entry[2] for entry in fallback[: search.max_candidates - len(candidates)]
  )
  return candidates
