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

"""Offline mesh grasp planning with the settings of an app config."""

import dataclasses
import os
import pathlib
import time

import numpy as np

from src.core import config
from src.grasping import candidates
from src.grasping.params import SEARCH_FIELDS

DEFAULT_CONFIG = "configs/lab_bb_01/app_config.yaml"


@dataclasses.dataclass(frozen=True)
class PlannerSetup:
  """Planner inputs that come from an app config."""

  gripper: candidates.GripperModel
  mesh: config.AntipodalMeshConfig
  search: candidates.SearchParams


def resolve(path: str) -> pathlib.Path:
  """Resolves `path` against the directory `bazel run` started in."""
  expanded = pathlib.Path(path).expanduser()
  if expanded.is_absolute():
    return expanded
  return pathlib.Path(os.environ.get("BUILD_WORKING_DIRECTORY", ".")) / expanded


def load_setup(config_path: str = DEFAULT_CONFIG) -> PlannerSetup:
  """Gripper and search settings from an app config's grasp.antipodal_mesh."""
  mesh = config.load_app_config(resolve(config_path)).grasp.antipodal_mesh
  if mesh.jaws is None:
    raise ValueError(f"Set grasp.antipodal_mesh.gripper in {config_path}.")
  return PlannerSetup(
    gripper=candidates.GripperModel(**dataclasses.asdict(mesh.jaws)),
    mesh=mesh,
    search=candidates.SearchParams(
      **{
        field: value
        for field in SEARCH_FIELDS
        if (value := getattr(mesh, field)) is not None
      }
    ),
  )


def rest_pose(vertices: np.ndarray) -> np.ndarray:
  """Identity rotation, lowest vertex on z = 0 (as the scene updates do)."""
  pose = np.eye(4)
  pose[2, 3] = -vertices[:, 2].min()
  return pose


def plan(
  vertices, triangles, setup: PlannerSetup
) -> tuple[list[candidates.Candidate], float]:
  """Runs top_down_grasps at rest_pose; returns (candidates, seconds)."""
  pose = rest_pose(vertices)
  start = time.perf_counter()
  grasps = candidates.top_down_grasps(
    vertices,
    triangles,
    pose,
    setup.gripper,
    pregrasp_distance_m=setup.mesh.pregrasp_distance_m,
    max_tilt_deg=setup.mesh.max_approach_tilt_deg,
    edge_margin_m=setup.mesh.contact_edge_margin_m,
    search=setup.search,
  )
  return grasps, time.perf_counter() - start
