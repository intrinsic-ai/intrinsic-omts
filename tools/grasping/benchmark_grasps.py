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

"""Times mesh grasp planning for .glb files, offline."""

import argparse
import dataclasses
import pathlib
import platform
import statistics

from src.grasping import mesh
from tools.grasping import grasp_tool_lib


@dataclasses.dataclass(frozen=True)
class Result:
  """Planning times of one mesh."""

  name: str
  triangles: int
  grasps: int
  seconds: tuple[float, ...]  # one per repeat, top_down_grasps only


def benchmark(
  glb_paths: list[str], setup: grasp_tool_lib.PlannerSetup, repeats: int
) -> list[Result]:
  """Plans grasps `repeats` times for each GLB."""
  if repeats < 1:
    raise ValueError(f"repeats must be 1 or more, got {repeats}.")
  results = []
  for glb_path in glb_paths:
    path = grasp_tool_lib.resolve(glb_path)
    vertices, triangles = mesh.read_glb(path, setup.search.max_triangles)
    seconds = []
    for _ in range(repeats):
      grasps, elapsed = grasp_tool_lib.plan(vertices, triangles, setup)
      seconds.append(elapsed)
    results.append(
      Result(path.stem, len(triangles), len(grasps), tuple(seconds))
    )
  return results


def cpu_name() -> str:
  """The CPU's model name, or platform.processor() if it is not listed."""
  try:
    cpuinfo = pathlib.Path("/proc/cpuinfo").read_text(encoding="utf-8")
  except OSError:
    cpuinfo = ""
  for line in cpuinfo.splitlines():
    key, _, value = line.partition(":")
    if key.strip() == "model name":
      return value.strip()
  return platform.processor()


def format_table(
  results: list[Result], setup: grasp_tool_lib.PlannerSetup, repeats: int
) -> str:
  """The results as a Markdown table under a line naming the conditions."""
  lines = [
    f"CPU: {cpu_name()}; num_samples {setup.search.num_samples}; "
    f"repeats {repeats}",
    "",
    "| Model | Triangles | Grasps | Median s | Min s | Max s |",
    "| :--- | ---: | ---: | ---: | ---: | ---: |",
  ]
  for result in results:
    lines.append(
      f"| {result.name} | {result.triangles} | {result.grasps} "
      f"| {statistics.median(result.seconds):.2f} "
      f"| {min(result.seconds):.2f} | {max(result.seconds):.2f} |"
    )
  return "\n".join(lines)


def main() -> None:
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("glb", nargs="+", help="Meshes to plan grasps for.")
  parser.add_argument(
    "--config",
    default=grasp_tool_lib.DEFAULT_CONFIG,
    help="App config whose grasp.antipodal_mesh settings are used.",
  )
  parser.add_argument(
    "--repeats", type=int, default=5, help="Planning runs per mesh."
  )
  args = parser.parse_args()
  setup = grasp_tool_lib.load_setup(args.config)
  results = benchmark(args.glb, setup, args.repeats)
  print(format_table(results, setup, args.repeats))


if __name__ == "__main__":
  main()
