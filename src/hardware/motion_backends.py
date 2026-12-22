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

"""Construction of the configured motion planning backend.

Supports `INTRINSIC` (built-in `ai.intrinsic.move_robot`) and `MOVEIT`
(two-stage MoveIt 2 planning plus `execute_geometric_trajectory`). Isolates
third-party MoveIt imports to this factory so `Robot` and behavior trees depend
only on `MotionBackendInterface`.
"""

from intrinsic.solutions import deployments

from src.core.config import MotionConfig, RobotConfig
from src.core.types import MotionPlannerType
from src.hardware.motion_backend import (
  DefaultMotionBackend,
  MotionBackendInterface,
)
from third_party.intrinsic_moveit.moveit_motion_backend import (
  MoveItTwoStageMotionBackend,
)


def create_motion_backend(
  planner_type: MotionPlannerType,
  solution: deployments.Solution,
  robot_config: RobotConfig,
  motion_config: MotionConfig,
) -> MotionBackendInterface:
  """Builds the motion backend selected for this run.

  Args:
      planner_type: Motion planner backend to construct.
      solution: Connected SBL deployment instance.
      robot_config: Robot arm part and tool frame configuration.
      motion_config: Motion planner tuning parameters for the cell.

  Returns:
      Configured `MotionBackendInterface` instance.

  Raises:
      ValueError: If `planner_type` is unhandled, or if MoveIt is selected and
        either required skill is missing from the solution.
  """
  if planner_type is MotionPlannerType.INTRINSIC:
    return DefaultMotionBackend(
      solution=solution,
      config=robot_config,
    )
  if planner_type is MotionPlannerType.MOVEIT:
    return MoveItTwoStageMotionBackend(
      solution=solution,
      robot_config=robot_config,
      group_name=motion_config.moveit_group_name,
      tool_frame_name=motion_config.moveit_tool_frame_name,
      timeout_ms=motion_config.moveit_timeout_ms,
      retry_attempts=motion_config.moveit_retry_attempts,
      blending_radius_rad=motion_config.blending_radius_rad,
      enable_collision_validation=motion_config.enable_collision_validation,
      settle_seconds=motion_config.moveit_settle_seconds,
    )
  raise ValueError(f"Unhandled motion planner backend '{planner_type}'.")
