# Copyright 2026 Intrinsic Innovation LLC
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     https://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""TEST ONLY (DO NOT MERGE TO MAIN): Perception-free MoveIt E2E test runner."""

from collections.abc import Sequence

from absl import app, flags, logging
from intrinsic.solutions import deployments

from src.behaviors.motion_planning_test_bt import (
  build_motion_planning_test_behavior_tree,
)
from src.core.config import AppConfig, load_app_config
from src.core.types import MotionPlannerType, SimulationMode
from src.hardware.motion_backend_factory import create_motion_backend
from src.hardware.robot import Robot
from src.utils.execution_utils import to_executive_simulation_mode

_CONFIG = flags.DEFINE_string(
  "config",
  "configs/omts/app_config.yaml",
  "Path to the cell YAML configuration file.",
)
_ADDRESS = flags.DEFINE_string(
  "address",
  "localhost:17080",
  "gRPC address of the running SBL solution deployment.",
)
_MOTION_PLANNER = flags.DEFINE_enum_class(
  "motion_planner",
  MotionPlannerType.MOVEIT,
  MotionPlannerType,
  "Motion planner backend to test ('moveit' or 'intrinsic').",
)
_SIMULATION_MODE = flags.DEFINE_enum_class(
  "simulation_mode",
  None,
  SimulationMode,
  "Executive execution mode: 'reality', 'preview', or 'fast_preview'.",
)
_NUM_CYCLES = flags.DEFINE_integer(
  "num_cycles",
  1,
  "Number of test cycles (1 = single, >1 = finite Loop, <=0 = continuous).",
)
_LINEAR_OFFSET_M = flags.DEFINE_float(
  "linear_offset_m",
  0.04,
  "Tool-Z translation magnitude in meters for the linear Cartesian test.",
)
_SKIP_JOINT_RETURN = flags.DEFINE_bool(
  "skip_joint_return",
  False,
  "If True, omit the final joint-space move back to the initial arm pose.",
)


def run_motion_planning_test_pipeline(
  solution_address: str,
  config: AppConfig,
  *,
  motion_planner: MotionPlannerType = MotionPlannerType.MOVEIT,
  simulation_mode: SimulationMode | None = None,
  num_cycles: int = 1,
  linear_offset_m: float = 0.04,
  skip_joint_return: bool = False,
) -> None:
  """Connects to the solution and executes the perception-free motion test BT.

  Args:
      solution_address: gRPC endpoint of the running SBL solution deployment.
      config: Validated cell configuration dataclass.
      motion_planner: Motion planner backend to test.
      simulation_mode: Optional executive execution mode override.
      num_cycles: Number of cycles to run.
      linear_offset_m: Tool-Z translation distance for the linear move test.
      skip_joint_return: Whether to skip the final joint-space return move.
  """
  logging.info(
    "Connecting to Intrinsic solution at %s (cell: %s, motion_planner: %s)...",
    solution_address,
    config.cell_name,
    motion_planner.value,
  )
  solution = deployments.connect(address=solution_address)
  motion_backend = create_motion_backend(
    planner_type=motion_planner,
    solution=solution,
    robot_config=config.robot,
    motion_config=config.motion,
  )
  robot = Robot(
    solution=solution,
    config=config.robot,
    motion_backend=motion_backend,
  )
  start_joints = (
    None
    if skip_joint_return
    else [float(j) for j in robot.arm_part.joint_positions]
  )
  if start_joints is not None:
    logging.info(
      "Captured start joint positions: %s",
      [round(j, 4) for j in start_joints],
    )

  tree = build_motion_planning_test_behavior_tree(
    robot=robot,
    config=config,
    start_joint_positions=start_joints,
    linear_offset_m=linear_offset_m,
    num_cycles=num_cycles,
  )
  exec_sim_mode = to_executive_simulation_mode(simulation_mode)
  logging.info(
    "Executing perception-free motion test BT (cycles=%d, mode=%s)...",
    num_cycles,
    simulation_mode.value if simulation_mode is not None else "default",
  )
  solution.executive.run(tree, simulation_mode=exec_sim_mode)


def main(argv: Sequence[str]) -> None:
  """Parses CLI flags and runs the perception-free motion planning test."""
  if len(argv) > 1:
    raise app.UsageError("Too many command-line arguments.")
  config = load_app_config(_CONFIG.value)
  run_motion_planning_test_pipeline(
    solution_address=_ADDRESS.value,
    config=config,
    motion_planner=_MOTION_PLANNER.value,
    simulation_mode=_SIMULATION_MODE.value,
    num_cycles=_NUM_CYCLES.value,
    linear_offset_m=_LINEAR_OFFSET_M.value,
    skip_joint_return=_SKIP_JOINT_RETURN.value,
  )


if __name__ == "__main__":
  app.run(main)
