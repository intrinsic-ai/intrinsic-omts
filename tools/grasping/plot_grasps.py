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

"""Plots the mesh grasps planned for .glb files to PNGs, offline."""

import argparse
import sys

import numpy as np
from matplotlib.collections import PolyCollection
from matplotlib.figure import Figure

from src.grasping import candidates, mesh
from tools.grasping import grasp_tool_lib


def draw(
  vertices,
  triangles,
  world_t_object,
  grasps: list[candidates.Candidate],
  gripper: candidates.GripperModel,
  title: str,
) -> Figure:
  """Returns top and side views, in mm, of the mesh and its grasps."""
  world = vertices @ world_t_object[:3, :3].T + world_t_object[:3, 3]
  figure = Figure(figsize=(10, 5))
  top, side = figure.subplots(1, 2)
  for axes, columns, name in (
    (top, [0, 1], "Top view"),
    (side, [0, 2], "Side view"),
  ):
    axes.add_collection(
      PolyCollection(
        1000 * world[triangles][:, :, columns],
        facecolors="lightgrey",
        edgecolors="lightgrey",
        linewidths=0.3,
      )
    )
    axes.set_title(name)
    axes.set_xlabel("x [mm]")
    axes.set_ylabel(f"{'xyz'[columns[1]]} [mm]")
    axes.set_aspect("equal", adjustable="datalim")

  # Worst first, so the best grasp is drawn on top.
  for rank, candidate in reversed(list(enumerate(grasps, start=1))):
    style = {"color": "tab:red"} if rank == 1 else {"color": "tab:blue"}
    style["alpha"] = 1.0 if rank == 1 else 0.5
    pose = candidate.grasp
    center = pose[:3, 3] + gripper.contact_depth_m * pose[:3, 2]
    half_span = pose[:3, 0] * candidate.width_m / 2
    contacts = 1000 * np.array([center - half_span, center + half_span])
    half_pad = 1000 * pose[:3, 1] * gripper.pad_width_m / 2
    for contact in contacts:
      pad = np.array([contact - half_pad, contact + half_pad])
      top.plot(pad[:, 0], pad[:, 1], linewidth=3, **style)
    top.plot(contacts[:, 0], contacts[:, 1], linewidth=0.8, **style)
    top.text(*(1000 * center[:2]), str(rank), ha="center", va="center", **style)
    approach = 1000 * np.array([candidate.pregrasp[:3, 3], center])
    side.plot(approach[:, 0], approach[:, 2], linewidth=0.8, **style)
    side.plot(contacts[:, 0], contacts[:, 2], "o", markersize=4, **style)

  for axes in (top, side):
    axes.autoscale_view()
  figure.suptitle(title)
  figure.tight_layout()
  return figure


def run(
  glb_paths: list[str], config_path: str, top: int, output_dir: str
) -> int:
  """Writes one PNG per GLB; returns 1 if any GLB got no grasps, else 0."""
  if top < 0:
    raise ValueError(f"top must be 0 or more, got {top}.")
  setup = grasp_tool_lib.load_setup(config_path)
  directory = grasp_tool_lib.resolve(output_dir)
  directory.mkdir(parents=True, exist_ok=True)
  status = 0
  for glb_path in glb_paths:
    path = grasp_tool_lib.resolve(glb_path)
    vertices, triangles = mesh.read_glb(path, setup.search.max_triangles)
    grasps, seconds = grasp_tool_lib.plan(vertices, triangles, setup)
    summary = f"{len(grasps)} grasps in {seconds:.1f} s"
    figure = draw(
      vertices,
      triangles,
      grasp_tool_lib.rest_pose(vertices),
      grasps[:top],
      setup.gripper,
      f"{path.stem}: {len(triangles)} triangles, {summary}",
    )
    png = directory / f"{path.stem}_grasps.png"
    figure.savefig(png, dpi=120)
    print(f"{path.stem}: {summary} -> {png}")
    if not grasps:
      status = 1
  return status


def main() -> None:
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("glb", nargs="+", help="Meshes to plan grasps for.")
  parser.add_argument(
    "--config",
    default=grasp_tool_lib.DEFAULT_CONFIG,
    help="App config whose grasp.antipodal_mesh settings are used.",
  )
  parser.add_argument(
    "--top", type=int, default=5, help="Number of best grasps to draw."
  )
  parser.add_argument(
    "--output_dir", default="/tmp/grasp_plots", help="Where the PNGs go."
  )
  args = parser.parse_args()
  sys.exit(run(args.glb, args.config, args.top, args.output_dir))


if __name__ == "__main__":
  main()
