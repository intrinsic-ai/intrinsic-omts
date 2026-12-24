// Copyright 2026 Intrinsic Innovation LLC
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     https://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "src/skills/execute_geometric_trajectory/execute_geometric_trajectory.h"

#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <utility>

#include "absl/cleanup/cleanup.h"
#include "absl/log/log.h"
#include "absl/status/status.h"
#include "absl/status/statusor.h"
#include "absl/strings/str_cat.h"
#include "absl/strings/str_format.h"
#include "absl/strings/string_view.h"
#include "absl/time/time.h"
#include "google/protobuf/message.h"
#include "intrinsic/connect/cc/grpc/channel.h"
#include "intrinsic/eigenmath/types.h"
#include "intrinsic/icon/cc_client/client.h"
#include "intrinsic/icon/cc_client/robot_config.h"
#include "intrinsic/icon/equipment/resolved_dependency_utils.h"
#include "intrinsic/icon/proto/generic_part_config.pb.h"
#include "intrinsic/icon/proto/joint_space.pb.h"
#include "intrinsic/icon/proto/part_status.pb.h"
#include "intrinsic/icon/proto/v1/condition_types.pb.h"
#include "intrinsic/icon/utils/arm_utils.h"
#include "intrinsic/kinematics/types/joint_limits.h"
#include "intrinsic/kinematics/types/joint_limits_xd.h"
#include "intrinsic/logging/data_logger_client.h"
#include "intrinsic/logging/log_item_builder.h"
#include "intrinsic/motion_planning/trajectory_execution_utils.h"
#include "intrinsic/skills/cc/skill_interface.h"
#include "intrinsic/skills/cc/skill_utils.h"
#include "intrinsic/skills/proto/footprint.pb.h"
#include "intrinsic/util/proto_time.h"
#include "intrinsic/util/status/status_macros.h"
#include "intrinsic/world/objects/kinematic_object.h"
#include "intrinsic/world/objects/object_world_client.h"
#include "intrinsic/world/proto/object_world_updates.pb.h"
#include "src/skills/execute_geometric_trajectory/execute_geometric_trajectory.pb.h"
#include "src/skills/execute_geometric_trajectory/geometric_trajectory_parameterizer.h"

namespace intrinsic::skills {
namespace {

using ::intrinsic_proto::assets::v1::ResolvedDependency;
using ::intrinsic_proto::icon::GenericPartConfig;
using ::intrinsic_proto::icon::PartStatus;
using ::intrinsic_proto::icon::v1::Condition;
using ::intrinsic_proto::motion_planning::v1::Path;
using ::intrinsic_proto::skills::ExecuteGeometricTrajectoryExecutionParameters;
using ::intrinsic_proto::skills::ExecuteGeometricTrajectoryParams;
using ::intrinsic_proto::skills::ExecuteGeometricTrajectoryReturnValue;
using ::intrinsic_proto::skills::Footprint;
using ::intrinsic_proto::skills::ObjectWorldReservation;
using ::intrinsic_proto::world::CollisionSettings;
using ::intrinsic_proto::world::ObjectReference;
using ::intrinsic_proto::world::ObjectWorldUpdate;
using JointTrajectoryPVAProto = ::intrinsic_proto::icon::JointTrajectoryPVA;

constexpr double kDefaultSettlingTimeoutSeconds = 2.0;
constexpr double kDefaultMaxStartPositionDeviationRad = 0.1;

absl::Status CheckStartPositionDrift(const eigenmath::VectorXd& current_joints,
                                     const Path& path,
                                     double max_deviation_rad) {
  if (!std::isfinite(max_deviation_rad) || max_deviation_rad < 0.0) {
    return MakeExecuteGeometricTrajectoryStatus(
        kJointLimitErrorCode, absl::StatusCode::kInvalidArgument,
        absl::StrFormat(
            "max_start_position_deviation_rad must be finite and >= 0, got %f.",
            max_deviation_rad));
  }
  if (path.waypoints().empty()) {
    return MakeExecuteGeometricTrajectoryStatus(
        kJointLimitErrorCode, absl::StatusCode::kInvalidArgument,
        "Geometric path must contain at least one waypoint.");
  }
  const auto& first_wp = path.waypoints(0);
  if (first_wp.joints_size() != current_joints.size()) {
    return MakeExecuteGeometricTrajectoryStatus(
        kJointLimitErrorCode, absl::StatusCode::kInvalidArgument,
        absl::StrFormat(
            "First waypoint has %d joints, but robot has %d joints.",
            first_wp.joints_size(), current_joints.size()));
  }

  double max_observed = 0.0;
  int worst_joint = -1;
  for (int j = 0; j < first_wp.joints_size(); ++j) {
    if (!std::isfinite(first_wp.joints(j))) {
      return MakeExecuteGeometricTrajectoryStatus(
          kJointLimitErrorCode, absl::StatusCode::kInvalidArgument,
          absl::StrFormat("First waypoint joint %d is not finite.", j));
    }
    const double diff = std::abs(first_wp.joints(j) - current_joints[j]);
    if (diff > max_observed) {
      max_observed = diff;
      worst_joint = j;
    }
  }
  if (max_observed > max_deviation_rad) {
    return MakeExecuteGeometricTrajectoryStatus(
        kStartPositionDriftErrorCode, absl::StatusCode::kFailedPrecondition,
        absl::StrFormat(
            "Start joint position drifted by %.4f rad on joint %d (limit "
            "%.4f rad). Replan from the current robot pose.",
            max_observed, worst_joint, max_deviation_rad));
  }
  return absl::OkStatus();
}

double MaxStartDeviation(const ExecuteGeometricTrajectoryParams& params) {
  return params.has_max_start_position_deviation_rad()
             ? params.max_start_position_deviation_rad()
             : kDefaultMaxStartPositionDeviationRad;
}

absl::StatusOr<JointLimits> ReadIconApplicationLimits(
    const icon::Client& icon_client, absl::string_view arm_part_name) {
  INTR_ASSIGN_OR_RETURN(const icon::RobotConfig robot_config,
                        icon_client.GetConfig());
  INTR_ASSIGN_OR_RETURN(const GenericPartConfig part_config,
                        robot_config.GetGenericPartConfig(arm_part_name));
  if (!part_config.has_joint_limits_config()) {
    return absl::FailedPreconditionError(absl::StrCat(
        "ICON part '", arm_part_name, "' does not expose JointLimitsConfig."));
  }
  return FromProto(part_config.joint_limits_config().application_limits());
}

// Collision validation defaults to on when blending is requested, because
// blending moves the trajectory away from the planned collision-free path.
bool ShouldValidateCollisions(const ExecuteGeometricTrajectoryParams& params) {
  if (params.has_enable_collision_validation()) {
    return params.enable_collision_validation();
  }
  return params.blending_radius_rad() > 0.0;
}

ParameterizeOptions BuildParameterizeOptions(
    const ExecuteGeometricTrajectoryParams& params,
    const CollisionValidationWorld* collision_world) {
  ParameterizeOptions opts;
  opts.blending_radius_rad = params.blending_radius_rad();
  if (params.has_joint_limits_override()) {
    opts.joint_limits_override = params.joint_limits_override();
  }
  opts.enable_strict_trajectory_fallback =
      !params.has_enable_strict_trajectory_fallback() ||
      params.enable_strict_trajectory_fallback();
  opts.collision_world = collision_world;
  return opts;
}

// Builds the optional collision world from `params`, then parameterizes
// `params.path()` against `application_limits`. The caller chooses where the
// limits come from.
absl::StatusOr<ParameterizedTrajectoryResult> ParameterizeFromParams(
    const ExecuteGeometricTrajectoryParams& params,
    const JointLimits& application_limits,
    const world::ObjectWorldClient& world_client,
    const GeometryLibrary& geometry_library,
    const world::KinematicObject& robot_object) {
  std::optional<CollisionValidationWorld> collision_world;
  if (ShouldValidateCollisions(params)) {
    std::optional<CollisionSettings> caller_settings;
    if (params.has_collision_settings()) {
      caller_settings = params.collision_settings();
    }
    std::optional<double> spacing_rad;
    if (params.has_collision_check_spacing_rad()) {
      spacing_rad = params.collision_check_spacing_rad();
    }
    INTR_ASSIGN_OR_RETURN(collision_world,
                          BuildCollisionValidationWorld(
                              world_client, geometry_library, robot_object,
                              caller_settings, spacing_rad));
  }
  return ParameterizeGeometricPath(
      params.path(), application_limits,
      BuildParameterizeOptions(
          params, collision_world.has_value() ? &*collision_world : nullptr));
}

ObjectWorldUpdate MakeJointPositionWorldUpdate(
    const world::KinematicObject& robot,
    const google::protobuf::RepeatedField<double>& position) {
  ObjectWorldUpdate update;
  auto* joints_req = update.mutable_update_object_joints();
  *joints_req->mutable_object() = robot.ObjectReference();
  *joints_req->mutable_joint_positions() = position;
  return update;
}

// Records one timed Object World update per trajectory sample so Preview
// animates the motion without changing Object World.
absl::Status RecordPreviewWorldUpdates(
    PreviewContext& context, const world::KinematicObject& robot_object,
    const JointTrajectoryPVAProto& trajectory) {
  absl::Duration previous_time = absl::ZeroDuration();
  for (int i = 0; i < trajectory.state_size(); ++i) {
    INTR_ASSIGN_OR_RETURN(const absl::Duration current_time,
                          ToAbslDuration(trajectory.time_since_start(i)));
    const absl::Duration delta = current_time - previous_time;
    INTR_RETURN_IF_ERROR(context.RecordWorldUpdate(
        MakeJointPositionWorldUpdate(robot_object,
                                     trajectory.state(i).position()),
        /*elapsed=*/delta, /*duration=*/delta));
    previous_time = current_time;
  }
  return absl::OkStatus();
}

// Reads the live commanded (or sensed) joints from ICON and writes them to
// Object World before drift checking and collision validation.
absl::StatusOr<eigenmath::VectorXd> SyncCommandedJointsToWorld(
    icon::Client& icon_client, absl::string_view arm_part_name,
    const world::KinematicObject& kinematic_object,
    world::ObjectWorldClient& world_client) {
  INTR_ASSIGN_OR_RETURN(const PartStatus part_status,
                        icon_client.GetSinglePartStatus(arm_part_name));
  eigenmath::VectorXd current_joints =
      icon::GetCommandedOrSensedJointPosition(part_status);
  INTR_RETURN_IF_ERROR(
      world_client.UpdateJointPositions(kinematic_object, current_joints));
  return current_joints;
}

// Reads the sensed joints from ICON and writes them to Object World. Runs on
// every Execute exit path, so failures are logged instead of returned.
void SyncSensedJointsToWorld(icon::Client& icon_client,
                             absl::string_view arm_part_name,
                             const world::KinematicObject& kinematic_object,
                             world::ObjectWorldClient& world_client) {
  absl::StatusOr<PartStatus> part_status =
      icon_client.GetSinglePartStatus(arm_part_name);
  if (!part_status.ok()) {
    LOG(WARNING) << "Failed to read ICON part status on exit: "
                 << part_status.status();
    return;
  }
  const eigenmath::VectorXd sensed = icon::GetSensedJointPosition(*part_status);
  const absl::Status update_status =
      world_client.UpdateJointPositions(kinematic_object, sensed);
  if (!update_status.ok()) {
    LOG(WARNING) << "Failed to sync sensed joint positions to Object World: "
                 << update_status;
  }
}

// Streams `trajectory` through ICON trajectory tracking. Returns whether the
// move-until condition stopped the motion early.
absl::StatusOr<bool> RunTrajectoryOnIcon(
    ExecuteContext& context, const icon::IconResolvedDependency& icon_dep,
    const std::string& arm_part_name,
    const ExecuteGeometricTrajectoryExecutionParameters& execution_parameters,
    const JointTrajectoryPVAProto& trajectory) {
  data_logger::LogAsync(
      data_logger::Builder::PackAnyFrom(trajectory)
          .WithContext(context.logging_context().data_logger_context)
          .WithEventSource(
              "skills.execute_geometric_trajectory.planned_trajectory")
          .Item());

  const bool use_is_settled =
      !execution_parameters.ignore_is_settled_condition();
  std::optional<Condition> move_until_condition;
  if (execution_parameters.has_move_until_signal_condition()) {
    move_until_condition = execution_parameters.move_until_signal_condition();
  }
  bool stopped_on_signal = false;
  const absl::Status exec_status = motion_planning::ExecuteJointTrajectory(
      context.logging_context().data_logger_context, icon_dep.channel,
      arm_part_name, trajectory, kDefaultSettlingTimeoutSeconds, use_is_settled,
      context.canceller(), move_until_condition, &stopped_on_signal);
  if (exec_status.ok()) {
    return stopped_on_signal;
  }
  if (absl::IsCancelled(exec_status)) {
    return exec_status;
  }
  return MakeExecuteGeometricTrajectoryStatus(
      kIconExecutionErrorCode, exec_status.code(),
      absl::StrCat("ICON trajectory execution failed: ", exec_status.message()),
      &exec_status);
}

std::unique_ptr<ExecuteGeometricTrajectoryReturnValue> MakeReturnValue(
    bool stopped_on_signal, double trajectory_duration_sec) {
  auto return_value = std::make_unique<ExecuteGeometricTrajectoryReturnValue>();
  return_value->set_stopped_on_signal(stopped_on_signal);
  return_value->set_trajectory_duration_sec(trajectory_duration_sec);
  return return_value;
}

}  // namespace

std::unique_ptr<SkillInterface> ExecuteGeometricTrajectory::CreateSkill() {
  return std::make_unique<ExecuteGeometricTrajectory>(
      [](const ResolvedDependency& dep, absl::Duration timeout) {
        return icon::ConnectToIconResolvedDependency(dep, timeout);
      });
}

ExecuteGeometricTrajectory::ExecuteGeometricTrajectory(
    IconConnector icon_connector)
    : icon_connector_(std::move(icon_connector)) {}

absl::StatusOr<Footprint> ExecuteGeometricTrajectory::GetFootprint(
    const GetFootprintRequest& request, GetFootprintContext& context) const {
  INTR_ASSIGN_OR_RETURN(const auto params,
                        request.params<ExecuteGeometricTrajectoryParams>());
  if (!params.has_arm_part()) {
    return absl::InvalidArgumentError(
        "Parameter 'arm_part' is required to compute the skill footprint.");
  }
  INTR_ASSIGN_OR_RETURN(
      const world::KinematicObject robot_object,
      context.object_world().GetKinematicObject(params.arm_part()));
  return CreateObjectReservationFootprint(robot_object.Name().value(),
                                          ObjectWorldReservation::WRITE);
}

absl::StatusOr<std::unique_ptr<google::protobuf::Message>>
ExecuteGeometricTrajectory::Preview(const PreviewRequest& request,
                                    PreviewContext& context) {
  INTR_ASSIGN_OR_RETURN(const auto params,
                        request.params<ExecuteGeometricTrajectoryParams>());
  if (!params.has_arm_part()) {
    return absl::InvalidArgumentError(
        "Parameter 'arm_part' is required for Preview.");
  }

  // Preview reads joints and limits from Object World and does not connect to
  // ICON.
  world::ObjectWorldClient& world_client = context.object_world();
  INTR_ASSIGN_OR_RETURN(const world::KinematicObject robot_object,
                        world_client.GetKinematicObject(params.arm_part()));
  INTR_RETURN_IF_ERROR(CheckStartPositionDrift(
      robot_object.JointPositions(), params.path(), MaxStartDeviation(params)));
  INTR_ASSIGN_OR_RETURN(const JointLimits application_limits,
                        ToJointLimits(robot_object.JointApplicationLimits()));

  INTR_ASSIGN_OR_RETURN(
      const ParameterizedTrajectoryResult parameterized,
      ParameterizeFromParams(params, application_limits, world_client,
                             context.geometry_library(), robot_object));
  INTR_RETURN_IF_ERROR(RecordPreviewWorldUpdates(
      context, robot_object, parameterized.trajectory_proto));
  return MakeReturnValue(/*stopped_on_signal=*/false,
                         parameterized.duration_sec);
}

absl::StatusOr<std::unique_ptr<google::protobuf::Message>>
ExecuteGeometricTrajectory::Execute(const ExecuteRequest& request,
                                    ExecuteContext& context) {
  INTR_ASSIGN_OR_RETURN(const auto params,
                        request.params<ExecuteGeometricTrajectoryParams>());

  world::ObjectWorldClient& world_client = context.object_world();

  INTR_ASSIGN_OR_RETURN(
      icon::IconResolvedDependency icon_dep,
      icon_connector_(params.robot(),
                      connect::kGrpcClientConnectDefaultTimeout));
  if (icon_dep.channel == nullptr) {
    return MakeExecuteGeometricTrajectoryStatus(
        kIconExecutionErrorCode, absl::StatusCode::kInternal,
        "ICON connector returned a null channel.");
  }

  INTR_ASSIGN_OR_RETURN(
      icon::PositionPartWithObject part_with_object,
      icon_dep.GetPositionPartAndKinematicObject(
          world_client,
          params.has_arm_part() ? params.arm_part() : ObjectReference{}));
  const std::string& arm_part_name = part_with_object.part_name;
  const world::KinematicObject& kinematic_object =
      part_with_object.kinematic_object;

  icon::Client icon_client(icon_dep.channel);

  // Sync final sensed joint positions back to Object World on any exit
  // (success, error, or cancellation).
  absl::Cleanup sync_world_on_exit = [&arm_part_name, &icon_client,
                                      &kinematic_object, &world_client]() {
    SyncSensedJointsToWorld(icon_client, arm_part_name, kinematic_object,
                            world_client);
  };

  // Execute reads joints and limits from ICON because ICON is the source of
  // truth for the live robot.
  INTR_ASSIGN_OR_RETURN(
      const eigenmath::VectorXd current_joints,
      SyncCommandedJointsToWorld(icon_client, arm_part_name, kinematic_object,
                                 world_client));
  INTR_RETURN_IF_ERROR(CheckStartPositionDrift(current_joints, params.path(),
                                               MaxStartDeviation(params)));
  INTR_ASSIGN_OR_RETURN(const JointLimits application_limits,
                        ReadIconApplicationLimits(icon_client, arm_part_name));

  INTR_ASSIGN_OR_RETURN(
      const ParameterizedTrajectoryResult parameterized,
      ParameterizeFromParams(params, application_limits, world_client,
                             context.geometry_library(), kinematic_object));

  if (parameterized.is_zero_motion) {
    context.canceller().Ready();
    if (context.canceller().cancelled()) {
      return absl::CancelledError("Execution cancelled before start.");
    }
    return MakeReturnValue(/*stopped_on_signal=*/false,
                           /*trajectory_duration_sec=*/0.0);
  }

  INTR_ASSIGN_OR_RETURN(const bool stopped_on_signal,
                        RunTrajectoryOnIcon(context, icon_dep, arm_part_name,
                                            params.execution_parameters(),
                                            parameterized.trajectory_proto));
  return MakeReturnValue(stopped_on_signal, parameterized.duration_sec);
}

}  // namespace intrinsic::skills
