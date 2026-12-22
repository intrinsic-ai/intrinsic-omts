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

"""Gripper geometry and search parameters for mesh grasp planning."""

import dataclasses
import math

MAX_TRIANGLES = 25000
FULL_PAD_SUPPORT = 4  # Both ends of both pads.

# (min, max) per field; int bounds are inclusive.
INT_BOUNDS = {
  "num_samples": (1, 20000),
  "max_candidates": (1, 1000),
  "seed": (0, 2**31 - 1),
  "max_triangles": (1, 100000),
}
# (min, max, min allowed, max allowed) per field; floats must be finite.
FLOAT_BOUNDS = {
  "friction_cone_half_angle_deg": (0.0, 90.0, False, False),
  "pad_contact_tolerance_m": (0.0, 0.01, True, True),
  "pad_edge_approach_clearance_m": (0.0, 0.01, True, True),
  "dedup_position_m": (0.0, 0.05, False, True),
  "dedup_yaw_deg": (0.0, 180.0, False, True),
}


@dataclasses.dataclass(frozen=True)
class SearchParams:
  """Tunes the grasp candidate search.

  Attributes:
    num_samples: Contact points sampled on the part's side faces.
    max_candidates: Maximum number of distinct candidates to return.
    seed: Sampling seed, so planning is repeatable.
    max_triangles: Meshes with more triangles are rejected.
    friction_cone_half_angle_deg: Largest angle between the jaw axis and
      either contact face normal.
    pad_contact_tolerance_m: Gap at which a pad end still touches.
    pad_edge_approach_clearance_m: Room required past the finger body at the
      pad edges.
    dedup_position_m: Grid step for grasp centers. Grasps that round to the
      same center and yaw step count as one.
    dedup_yaw_deg: Yaw step used to tell grasps apart.
  """

  num_samples: int = 4000
  max_candidates: int = 20
  seed: int = 42
  max_triangles: int = MAX_TRIANGLES
  friction_cone_half_angle_deg: float = 15.0
  pad_contact_tolerance_m: float = 0.002
  pad_edge_approach_clearance_m: float = 0.002
  dedup_position_m: float = 0.002
  dedup_yaw_deg: float = 10.0

  def __post_init__(self):
    for name in SEARCH_FIELDS:
      check_search_value(name, getattr(self, name))


SEARCH_FIELDS = tuple(f.name for f in dataclasses.fields(SearchParams))


def check_search_value(name, value, prefix=""):
  """Raises ValueError naming `prefix + name` if `value` is out of contract.

  Int fields reject bool and non-int types; float fields accept int or float
  (not bool) and reject NaN/inf.
  """
  if name in INT_BOUNDS:
    low, high = INT_BOUNDS[name]
    rule = f"an integer in [{low}, {high}]"
    valid = type(value) is int and low <= value <= high
  else:
    low, high, low_closed, high_closed = FLOAT_BOUNDS[name]
    rule = (
      f"a number in {'[' if low_closed else '('}{low:g}, "
      f"{high:g}{']' if high_closed else ')'}"
    )
    valid = (
      isinstance(value, (int, float))
      and not isinstance(value, bool)
      and math.isfinite(value)
      and (low <= value if low_closed else low < value)
      and (value <= high if high_closed else value < high)
    )
  if not valid:
    raise ValueError(f"{prefix}{name} must be {rule}, got {value!r}.")


@dataclasses.dataclass(frozen=True)
class GripperModel:
  """Parallel-jaw geometry that matters for choosing contacts.

  Attributes:
    min_width_m: Smallest jaw gap the fingers can close to.
    max_width_m: Jaw gap when fully open.
    contact_depth_m: Distance along the tool z axis from the tool frame to the
      point where the finger pads meet the part.
    pad_width_m: Optional horizontal pad span across the contact face,
      perpendicular to the closing direction. Zero disables pad-edge clearance
      and pad-end support checks.
    pad_overhang_m: Optional distance each pad end may overhang past the
      contact face while still counting as supported.
    finger_thickness_m: Finger body thickness behind the open pad face,
      checked for clearance along the jaw axis.
    finger_reach_m: Optional largest height of the part above the contact
      point, before it meets the gripper between the fingers. Zero disables
      the limit.
  """

  min_width_m: float
  max_width_m: float
  contact_depth_m: float
  pad_width_m: float = 0.0
  pad_overhang_m: float = 0.0
  finger_thickness_m: float = 0.0
  finger_reach_m: float = 0.0

  def __post_init__(self):
    for field in dataclasses.fields(self):
      value = getattr(self, field.name)
      if not math.isfinite(value) or value < 0:
        raise ValueError(f"{field.name} must be finite and nonnegative.")
    if self.min_width_m > self.max_width_m:
      raise ValueError("min_width_m must not exceed max_width_m.")
