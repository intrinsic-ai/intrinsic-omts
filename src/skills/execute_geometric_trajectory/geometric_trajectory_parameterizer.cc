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

#include "src/skills/execute_geometric_trajectory/geometric_trajectory_parameterizer.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "absl/log/log.h"
#include "absl/status/status.h"
#include "absl/status/statusor.h"
#include "absl/strings/str_cat.h"
#include "absl/strings/str_format.h"
#include "absl/strings/string_view.h"
#include "absl/time/clock.h"
#include "absl/time/time.h"
#include "absl/types/span.h"
#include "intrinsic/eigenmath/types.h"
#include "intrinsic/geometry/storage/geometry_library.h"
#include "intrinsic/icon/proto/joint_space.pb.h"
#include "intrinsic/icon/proto/joint_trajectory_conversion.h"
#include "intrinsic/kinematics/types/cartesian_limits.h"
#include "intrinsic/kinematics/types/joint_limits.h"
#include "intrinsic/kinematics/types/joint_trajectories.h"
#include "intrinsic/motion_planning/path_planning/path_segment.h"
#include "intrinsic/motion_planning/proto/v1/motion_planning.pb.h"
#include "intrinsic/motion_planning/proto/v1/motion_planning_limits.pb.h"
#include "intrinsic/motion_planning/trajectory_planning/path_refinement/path_refinement_utils.h"
#include "intrinsic/motion_planning/trajectory_planning/topp/path_and_trajectory.h"
#include "intrinsic/motion_planning/trajectory_planning/topp/refine_path_and_compute_acceleration_limited_trajectory.h"
#include "intrinsic/motion_planning/trajectory_planning/topp/topp_options.h"
#include "intrinsic/motion_planning/trajectory_planning/trajectory_utils.h"
#include "intrinsic/motion_planning/trajectory_planning/validation.h"
#include "intrinsic/util/status/get_extended_status.h"
#include "intrinsic/util/status/status_builder.h"
#include "intrinsic/util/status/status_macros.h"
#include "intrinsic/world/collision/collision_context.pb.h"
#include "intrinsic/world/conversion/world_from_object_proto.h"
#include "intrinsic/world/entity_id.h"
#include "intrinsic/world/geometry_types.h"
#include "intrinsic/world/objects/kinematic_object.h"
#include "intrinsic/world/objects/object_world_client.h"
#include "intrinsic/world/objects/world_object.h"
#include "intrinsic/world/proto/collision_settings.pb.h"
#include "intrinsic/world/proto/object_world_service.pb.h"
#include "intrinsic/world/util/download_world_util.h"
#include "intrinsic/world/world.h"

namespace intrinsic::skills {
namespace {

using ::intrinsic_proto::RepeatedDouble;
using ::intrinsic_proto::icon::JointVec;
using ::intrinsic_proto::motion_planning::v1::JointLimitsUpdate;
using ::intrinsic_proto::motion_planning::v1::Path;
using ::intrinsic_proto::status::ExtendedStatus;
using ::intrinsic_proto::world::CollisionSettings;
using ::intrinsic_proto::world::ListObjectsResponse;
using JointTrajectoryPVAProto = ::intrinsic_proto::icon::JointTrajectoryPVA;

// Small boundary tolerance (matching move_robot.cc) to absorb floating-point
// jitter near joint limits before rejecting a waypoint.
constexpr double kJointPositionBoundaryToleranceRad = 1e-4;

// PathPolyline::ValidatePathSegment requires strictly positive blending
// deviations (> 0.0), matching kMinimumLowLevelJointBlendingDeviationRad.
constexpr double kMinPathSegmentBlendingRad = 1e-5;

double MaxAbsDiff(const eigenmath::VectorNd& a, const eigenmath::VectorNd& b) {
  return (a - b).cwiseAbs().maxCoeff();
}

absl::StatusOr<RobotCollectionsEntityId> ResolveRobotEntityId(
    const World& entity_world, absl::string_view robot_name) {
  absl::StatusOr<EntityId> alias_id = entity_world.FindByAlias(robot_name);
  if (alias_id.ok()) {
    return entity_world.ValidateEntity<RobotCollectionsEntityId>(*alias_id);
  }
  for (const RobotCollectionsEntityId& candidate_id :
       entity_world.GetTypedEntityIds<RobotCollectionsEntityId>()) {
    if (entity_world.GetLocalNameForEntityById(candidate_id) == robot_name) {
      return candidate_id;
    }
  }
  return absl::NotFoundError(
      absl::StrCat("Robot '", robot_name,
                   "' was not found in local collision entity World."));
}

// Checks DOF count, finiteness, and position bounds (with
// `kJointPositionBoundaryToleranceRad`) of waypoint `index`, and returns the
// waypoint clamped into `[min_position, max_position]`.
absl::StatusOr<eigenmath::VectorNd> ValidateAndClampWaypoint(
    const JointVec& waypoint, int index, const JointLimits& limits) {
  const int num_dofs = static_cast<int>(limits.size());
  if (waypoint.joints_size() != num_dofs) {
    return MakeExecuteGeometricTrajectoryStatus(
        kJointLimitErrorCode, absl::StatusCode::kInvalidArgument,
        absl::StrFormat("Waypoint %d has %d joints, expected %d.", index,
                        waypoint.joints_size(), num_dofs));
  }
  eigenmath::VectorNd q(num_dofs);
  for (int j = 0; j < num_dofs; ++j) {
    const double v = waypoint.joints(j);
    if (!std::isfinite(v)) {
      return MakeExecuteGeometricTrajectoryStatus(
          kJointLimitErrorCode, absl::StatusCode::kInvalidArgument,
          absl::StrFormat("Waypoint %d joint %d has non-finite value.", index,
                          j));
    }
    const double lower = limits.min_position[j];
    const double upper = limits.max_position[j];
    if (v < lower - kJointPositionBoundaryToleranceRad ||
        v > upper + kJointPositionBoundaryToleranceRad) {
      return MakeExecuteGeometricTrajectoryStatus(
          kJointLimitErrorCode, absl::StatusCode::kInvalidArgument,
          absl::StrFormat("Waypoint %d joint %d value %.6f rad is outside "
                          "limits [%.6f, %.6f] rad.",
                          index, j, v, lower, upper));
    }
    q[j] = std::clamp(v, lower, upper);
  }
  return q;
}

// Removes adjacent waypoints within `kJointConfigEqualityMarginRad` while
// keeping the exact final waypoint. No two adjacent returned waypoints are
// within the margin. A single returned waypoint means zero motion.
std::vector<eigenmath::VectorNd> DeduplicateAdjacentWaypoints(
    const std::vector<eigenmath::VectorNd>& validated) {
  constexpr double kMargin = intrinsic::topp::kJointConfigEqualityMarginRad;
  std::vector<eigenmath::VectorNd> deduplicated;
  deduplicated.reserve(validated.size());
  deduplicated.push_back(validated.front());
  for (size_t i = 1; i < validated.size(); ++i) {
    if (MaxAbsDiff(validated[i], deduplicated.back()) > kMargin) {
      deduplicated.push_back(validated[i]);
    }
  }
  // The final waypoint may have collapsed into the last kept waypoint. Drop
  // kept tail waypoints that sit within the margin of the final waypoint, then
  // replace the last kept waypoint with the exact final waypoint.
  const eigenmath::VectorNd& final_waypoint = validated.back();
  while (deduplicated.size() >= 2 &&
         MaxAbsDiff(deduplicated[deduplicated.size() - 2], final_waypoint) <=
             kMargin) {
    deduplicated.pop_back();
  }
  if (deduplicated.size() >= 2) {
    deduplicated.back() = final_waypoint;
  }
  return deduplicated;
}

// Validates waypoints and removes adjacent duplicates within
// `intrinsic::topp::kJointConfigEqualityMarginRad`.
absl::StatusOr<std::vector<eigenmath::VectorNd>> ValidateAndDeduplicatePath(
    const Path& path, const JointLimits& limits) {
  if (limits.size() == 0 || !limits.IsSizeConsistent() || !limits.IsValid()) {
    return MakeExecuteGeometricTrajectoryStatus(
        kJointLimitErrorCode, absl::StatusCode::kInvalidArgument,
        "Robot joint limits are invalid or inconsistent.");
  }
  if (path.waypoints().empty()) {
    return MakeExecuteGeometricTrajectoryStatus(
        kJointLimitErrorCode, absl::StatusCode::kInvalidArgument,
        "Geometric path must contain at least one waypoint.");
  }

  std::vector<eigenmath::VectorNd> validated;
  validated.reserve(path.waypoints_size());
  for (int i = 0; i < path.waypoints_size(); ++i) {
    INTR_ASSIGN_OR_RETURN(
        eigenmath::VectorNd q,
        ValidateAndClampWaypoint(path.waypoints(i), i, limits));
    validated.push_back(std::move(q));
  }
  return DeduplicateAdjacentWaypoints(validated);
}

absl::Status ValidateRepeatedDouble(const RepeatedDouble& field, int num_dofs,
                                    absl::string_view field_name,
                                    bool require_positive) {
  if (field.values_size() != num_dofs) {
    return MakeExecuteGeometricTrajectoryStatus(
        kJointLimitErrorCode, absl::StatusCode::kInvalidArgument,
        absl::StrFormat("joint_limits_override.%s has %d entries, expected %d.",
                        field_name, field.values_size(), num_dofs));
  }
  for (int j = 0; j < num_dofs; ++j) {
    const double v = field.values(j);
    if (!std::isfinite(v)) {
      return MakeExecuteGeometricTrajectoryStatus(
          kJointLimitErrorCode, absl::StatusCode::kInvalidArgument,
          absl::StrFormat("joint_limits_override.%s[%d] is not finite.",
                          field_name, j));
    }
    if (require_positive && v <= 0.0) {
      return MakeExecuteGeometricTrajectoryStatus(
          kJointLimitErrorCode, absl::StatusCode::kInvalidArgument,
          absl::StrFormat("joint_limits_override.%s[%d] must be > 0, got %.6f.",
                          field_name, j, v));
    }
  }
  return absl::OkStatus();
}

// Which side of `limits` an override field tightens.
enum class BoundSide { kLower, kUpper };

// Validates `field` and moves each entry of `limits` inward toward it. Lower
// bounds take the larger value and upper bounds take the smaller value.
absl::Status ApplyInwardBound(const RepeatedDouble& field,
                              absl::string_view field_name,
                              bool require_positive, BoundSide side,
                              eigenmath::VectorNd& limits) {
  const int num_dofs = static_cast<int>(limits.size());
  INTR_RETURN_IF_ERROR(
      ValidateRepeatedDouble(field, num_dofs, field_name, require_positive));
  for (int j = 0; j < num_dofs; ++j) {
    limits[j] = side == BoundSide::kLower
                    ? std::max(limits[j], field.values(j))
                    : std::min(limits[j], field.values(j));
  }
  return absl::OkStatus();
}

absl::Status CheckPositionRangesNonEmpty(const JointLimits& limits) {
  for (int j = 0; j < static_cast<int>(limits.size()); ++j) {
    if (limits.min_position[j] > limits.max_position[j]) {
      return MakeExecuteGeometricTrajectoryStatus(
          kJointLimitErrorCode, absl::StatusCode::kInvalidArgument,
          absl::StrFormat(
              "Merged position limits for joint %d are empty: [%.6f, %.6f].", j,
              limits.min_position[j], limits.max_position[j]));
    }
  }
  return absl::OkStatus();
}

// Builds the ExtendedStatus context entry for `underlying_status`.
ExtendedStatus MakeUnderlyingContext(const absl::Status& underlying_status) {
  std::optional<ExtendedStatus> inner_es = GetExtendedStatus(underlying_status);
  if (inner_es.has_value()) {
    return *std::move(inner_es);
  }
  ExtendedStatus context_es;
  context_es.mutable_status_code()->set_code(
      static_cast<uint32_t>(underlying_status.code()));
  context_es.set_title(
      absl::StrFormat("Underlying error (%s)",
                      absl::StatusCodeToString(underlying_status.code())));
  context_es.mutable_user_report()->set_message(underlying_status.message());
  return context_es;
}

// Puts caller rules ahead of world rules, because the first matching rule wins
// in CoalCollisionChecker. The caller minimum margin wins over the world one.
CollisionSettings MergeCollisionSettings(
    const CollisionSettings& world_settings,
    const std::optional<CollisionSettings>& caller_settings) {
  CollisionSettings effective_settings;
  if (caller_settings.has_value()) {
    effective_settings.mutable_collision_rules()->CopyFrom(
        caller_settings->collision_rules());
  }
  for (const auto& rule : world_settings.collision_rules()) {
    *effective_settings.add_collision_rules() = rule;
  }
  if (caller_settings.has_value() && caller_settings->has_minimum_margin()) {
    effective_settings.set_minimum_margin(caller_settings->minimum_margin());
  } else if (world_settings.has_minimum_margin()) {
    effective_settings.set_minimum_margin(world_settings.minimum_margin());
  }
  return effective_settings;
}

// Runs `CheckCollisions` on `trajectory` when `collision_world` is set.
// Returns OK when `collision_world` is null. On collision, returns a
// `kCollisionValidationErrorCode` (10201) status whose message starts with
// `failure_prefix`.
absl::Status ValidateTrajectoryCollisions(
    const CollisionValidationWorld* collision_world,
    const JointTrajectoryPVA& trajectory, absl::string_view failure_prefix) {
  if (collision_world == nullptr) {
    return absl::OkStatus();
  }
  // InnerWorld::GetCollisionChecker appends world->GetDefaultRuleSet()
  // automatically, so passing an empty RuleSet applies the merged
  // CollisionSettings configured in BuildCollisionValidationWorld.
  const absl::Status collision_status = CheckCollisions(
      *collision_world->world, collision_world->robot_id,
      collision_world->collision_checker_config, trajectory,
      /*collision_rule_set=*/{}, collision_world->collision_check_spacing_rad);
  if (collision_status.ok()) {
    return collision_status;
  }
  return MakeExecuteGeometricTrajectoryStatus(
      kCollisionValidationErrorCode, absl::StatusCode::kFailedPrecondition,
      absl::StrCat(failure_prefix, collision_status.message()),
      &collision_status);
}

absl::StatusOr<ParameterizedTrajectoryResult> ToParameterizedResult(
    const JointTrajectoryPVA& trajectory, double blending_radius_rad,
    bool is_zero_motion) {
  INTR_ASSIGN_OR_RETURN(JointTrajectoryPVAProto trajectory_proto,
                        ToProto(trajectory));
  return ParameterizedTrajectoryResult{
      .trajectory_proto = std::move(trajectory_proto),
      .duration_sec =
          is_zero_motion ? 0.0 : absl::ToDoubleSeconds(trajectory.Duration()),
      .is_zero_motion = is_zero_motion,
      .final_blending_radius_rad = blending_radius_rad,
  };
}

// Single-waypoint or all-duplicate paths short-circuit to zero motion.
absl::StatusOr<ParameterizedTrajectoryResult> ParameterizeZeroMotion(
    const eigenmath::VectorNd& waypoint,
    const CollisionValidationWorld* collision_world) {
  INTR_ASSIGN_OR_RETURN(const JointTrajectoryPVA zero_traj,
                        ZeroMotionTrajectory(waypoint));
  INTR_RETURN_IF_ERROR(ValidateTrajectoryCollisions(
      collision_world, zero_traj, "Robot configuration is in collision: "));
  return ToParameterizedResult(zero_traj, /*blending_radius_rad=*/0.0,
                               /*is_zero_motion=*/true);
}

// Runs B-spline blending and TOPP-RA on `waypoints` with `blending_radius_rad`
// at interior waypoints, and checks the ICON sample count limit.
absl::StatusOr<JointTrajectoryPVA> ComputeBlendedTrajectory(
    const std::vector<eigenmath::VectorNd>& waypoints,
    const JointLimits& limits, double blending_radius_rad) {
  PathSegment segment;
  segment.type = PathSegment::Type::kJoint;
  segment.joint_configurations = waypoints;
  segment.joint_blending_parameter_rad.assign(
      waypoints.size(),
      std::max(blending_radius_rad, kMinPathSegmentBlendingRad));
  segment.joint_blending_parameter_rad.front() = kMinPathSegmentBlendingRad;
  segment.joint_blending_parameter_rad.back() = kMinPathSegmentBlendingRad;
  segment.joint_limits = limits;
  segment.cartesian_limits = CartesianLimits::Unlimited();

  absl::StatusOr<intrinsic::topp::PathAndTrajectory> path_and_traj =
      intrinsic::topp::RefinePathAndComputeAccelerationLimitedTrajectory(
          intrinsic::topp::DefaultToppOptions(),
          absl::MakeConstSpan(&segment, 1),
          /*chain=*/nullptr, /*dynamics=*/nullptr);
  if (!path_and_traj.ok()) {
    return MakeExecuteGeometricTrajectoryStatus(
        kTimeParameterizationErrorCode, absl::StatusCode::kInternal,
        absl::StrCat("TOPP-RA trajectory generation failed: ",
                     path_and_traj.status().message()),
        &path_and_traj.status());
  }
  JointTrajectoryPVA trajectory =
      std::move(path_and_traj->trajectory_result.trajectory);
  if (trajectory.size() > kMaxTrajectorySamples) {
    return MakeExecuteGeometricTrajectoryStatus(
        kTimeParameterizationErrorCode, absl::StatusCode::kResourceExhausted,
        absl::StrFormat("Trajectory sample count %zu exceeds ICON limit %zu.",
                        trajectory.size(), kMaxTrajectorySamples));
  }
  return trajectory;
}

}  // namespace

absl::Status MakeExecuteGeometricTrajectoryStatus(
    uint32_t code, absl::StatusCode generic_code,
    absl::string_view user_message, const absl::Status* underlying_status) {
  StatusBuilder::ExtendedStatusOptions options;
  options.timestamp = absl::Now();
  options.user_message = std::string(user_message);
  options.generic_code = generic_code;
  if (underlying_status != nullptr && !underlying_status->ok()) {
    options.context.push_back(MakeUnderlyingContext(*underlying_status));
  }
  return StatusBuilder(kExecuteGeometricTrajectorySkillId, code, options);
}

double NextFallbackBlendingRadius(double current_blend_rad, int attempt) {
  const double halved = current_blend_rad * 0.5;
  if (halved < kMinFallbackBlendingRadiusRad ||
      attempt + 1 >= kMaxBlendFallbackIterations) {
    return 0.0;
  }
  return halved;
}

absl::StatusOr<std::optional<CollisionValidationWorld>>
BuildCollisionValidationWorld(
    const world::ObjectWorldClient& world_client,
    const GeometryLibrary& geometry_library,
    const world::KinematicObject& robot_object,
    const std::optional<CollisionSettings>& caller_collision_settings,
    std::optional<double> collision_check_spacing_rad) {
  if (collision_check_spacing_rad.has_value() &&
      (!std::isfinite(*collision_check_spacing_rad) ||
       *collision_check_spacing_rad <= 0.0)) {
    return MakeExecuteGeometricTrajectoryStatus(
        kJointLimitErrorCode, absl::StatusCode::kInvalidArgument,
        absl::StrFormat(
            "collision_check_spacing_rad must be finite and > 0, got %f.",
            *collision_check_spacing_rad));
  }

  INTR_ASSIGN_OR_RETURN(const CollisionSettings world_settings,
                        world_client.GetCollisionSettings());

  // MakeRuleSet returns InvalidArgumentError when disable_collision_checking
  // is true, so short-circuit here before constructing the entity World.
  if (world_settings.disable_collision_checking() ||
      (caller_collision_settings.has_value() &&
       caller_collision_settings->disable_collision_checking())) {
    return std::nullopt;
  }

  INTR_ASSIGN_OR_RETURN(std::vector<world::WorldObject> world_objects,
                        world_client.ListObjects());
  ListObjectsResponse list_response;
  for (const world::WorldObject& obj : world_objects) {
    *list_response.add_objects() = obj.Proto();
  }

  INTR_ASSIGN_OR_RETURN(
      World entity_world,
      world::CreateEntityWorldFromProto(
          list_response,
          MergeCollisionSettings(world_settings, caller_collision_settings)));

  // CreateEntityWorldFromProto stores GeometryComponent protos without
  // deserializing collision meshes; deserialize explicitly before checking.
  INTR_RETURN_IF_ERROR(DeserializeWorldGeometries(
      entity_world, geometry_library.Deserializer(), kKindCollisionGeometry));

  INTR_ASSIGN_OR_RETURN(
      RobotCollectionsEntityId robot_id,
      ResolveRobotEntityId(entity_world, robot_object.Name().value()));

  CollisionValidationWorld result;
  result.world = std::make_unique<World>(std::move(entity_world));
  result.robot_id = robot_id;
  result.collision_check_spacing_rad = collision_check_spacing_rad;
  return result;
}

absl::StatusOr<JointLimits> MergeJointLimitsInward(
    const JointLimits& application_limits,
    const std::optional<JointLimitsUpdate>& override_limits) {
  if (application_limits.size() == 0 ||
      !application_limits.IsSizeConsistent() || !application_limits.IsValid()) {
    return MakeExecuteGeometricTrajectoryStatus(
        kJointLimitErrorCode, absl::StatusCode::kInvalidArgument,
        "ICON application joint limits are invalid.");
  }
  if (!override_limits.has_value()) {
    return application_limits;
  }

  JointLimits merged = application_limits;
  const JointLimitsUpdate& update = *override_limits;
  if (update.has_min_position()) {
    INTR_RETURN_IF_ERROR(ApplyInwardBound(
        update.min_position(), "min_position", /*require_positive=*/false,
        BoundSide::kLower, merged.min_position));
  }
  if (update.has_max_position()) {
    INTR_RETURN_IF_ERROR(ApplyInwardBound(
        update.max_position(), "max_position", /*require_positive=*/false,
        BoundSide::kUpper, merged.max_position));
  }
  INTR_RETURN_IF_ERROR(CheckPositionRangesNonEmpty(merged));
  if (update.has_max_velocity()) {
    INTR_RETURN_IF_ERROR(ApplyInwardBound(
        update.max_velocity(), "max_velocity", /*require_positive=*/true,
        BoundSide::kUpper, merged.max_velocity));
  }
  if (update.has_max_acceleration()) {
    INTR_RETURN_IF_ERROR(ApplyInwardBound(
        update.max_acceleration(), "max_acceleration",
        /*require_positive=*/true, BoundSide::kUpper, merged.max_acceleration));
  }
  if (update.has_max_jerk()) {
    INTR_RETURN_IF_ERROR(ApplyInwardBound(update.max_jerk(), "max_jerk",
                                          /*require_positive=*/true,
                                          BoundSide::kUpper, merged.max_jerk));
  }
  return merged;
}

absl::StatusOr<ParameterizedTrajectoryResult> ParameterizeGeometricPath(
    const Path& path, const JointLimits& application_limits,
    const ParameterizeOptions& options) {
  if (!std::isfinite(options.blending_radius_rad) ||
      options.blending_radius_rad < 0.0) {
    return MakeExecuteGeometricTrajectoryStatus(
        kJointLimitErrorCode, absl::StatusCode::kInvalidArgument,
        absl::StrFormat("blending_radius_rad must be finite and >= 0, got %f.",
                        options.blending_radius_rad));
  }

  INTR_ASSIGN_OR_RETURN(const JointLimits effective_limits,
                        MergeJointLimitsInward(application_limits,
                                               options.joint_limits_override));
  INTR_ASSIGN_OR_RETURN(const std::vector<eigenmath::VectorNd> waypoints,
                        ValidateAndDeduplicatePath(path, effective_limits));
  if (waypoints.size() == 1) {
    return ParameterizeZeroMotion(waypoints.front(), options.collision_world);
  }

  double current_blend_rad = options.blending_radius_rad;
  for (int attempt = 0; attempt <= kMaxBlendFallbackIterations; ++attempt) {
    INTR_ASSIGN_OR_RETURN(const JointTrajectoryPVA trajectory,
                          ComputeBlendedTrajectory(waypoints, effective_limits,
                                                   current_blend_rad));
    const absl::Status collision_status = ValidateTrajectoryCollisions(
        options.collision_world, trajectory,
        "Parameterized trajectory failed collision check: ");
    if (collision_status.ok()) {
      return ToParameterizedResult(trajectory, current_blend_rad,
                                   /*is_zero_motion=*/false);
    }
    if (!options.enable_strict_trajectory_fallback ||
        current_blend_rad <= 0.0) {
      return collision_status;
    }
    const double next_blend_rad =
        NextFallbackBlendingRadius(current_blend_rad, attempt);
    LOG(WARNING) << "Blended trajectory collided at blending_radius_rad="
                 << current_blend_rad << "; retrying with " << next_blend_rad
                 << " rad.";
    current_blend_rad = next_blend_rad;
  }

  return MakeExecuteGeometricTrajectoryStatus(
      kCollisionValidationErrorCode, absl::StatusCode::kFailedPrecondition,
      "Exhausted blend-radius tightening fallback without finding a "
      "collision-free trajectory.");
}

}  // namespace intrinsic::skills
