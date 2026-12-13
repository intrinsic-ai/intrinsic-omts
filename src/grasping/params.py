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

"""Gripper geometry and limits for mesh grasp planning."""

import dataclasses

MAX_TRIANGLES = 10000
APPROACH_CLEARANCE_M = 0.002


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
  """

  min_width_m: float
  max_width_m: float
  contact_depth_m: float
  pad_width_m: float = 0.0
  pad_overhang_m: float = 0.0
  finger_thickness_m: float = 0.0
