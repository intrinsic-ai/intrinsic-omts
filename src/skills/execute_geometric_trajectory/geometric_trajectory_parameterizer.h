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

#ifndef SRC_SKILLS_EXECUTE_GEOMETRIC_TRAJECTORY_GEOMETRIC_TRAJECTORY_PARAMETERIZER_H_
#define SRC_SKILLS_EXECUTE_GEOMETRIC_TRAJECTORY_GEOMETRIC_TRAJECTORY_PARAMETERIZER_H_

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>

#include "absl/status/status.h"
#include "absl/status/statusor.h"
#include "absl/strings/string_view.h"
#include "intrinsic/geometry/storage/geometry_library.h"
#include "intrinsic/icon/proto/joint_space.pb.h"
#include "intrinsic/kinematics/types/joint_limits.h"
#include "intrinsic/motion_planning/proto/v1/motion_planning.pb.h"
#include "intrinsic/motion_planning/proto/v1/motion_planning_limits.pb.h"
#include "intrinsic/world/entity_id.h"
#include "intrinsic/world/objects/kinematic_object.h"
#include "intrinsic/world/objects/object_world_client.h"
#include "intrinsic/world/proto/collision_checker_config.pb.h"
#include "intrinsic/world/proto/collision_settings.pb.h"
#include "intrinsic/world/world.h"

namespace intrinsic::skills {

// Skill ID and structured extended status codes matching the skill manifest.
inline constexpr absl::string_view kExecuteGeometricTrajectorySkillId =
    "ai.intrinsic.execute_geometric_trajectory";

inline constexpr uint32_t kStartPositionDriftErrorCode = 10101;
inline constexpr uint32_t kCollisionValidationErrorCode = 10201;
inline constexpr uint32_t kJointLimitErrorCode = 10501;
inline constexpr uint32_t kTimeParameterizationErrorCode = 10601;
inline constexpr uint32_t kIconExecutionErrorCode = 10701;

// ICON's upper bound on JointTrajectoryPVA sample count.
inline constexpr size_t kMaxTrajectorySamples = 1'000'000;

// Below this radius, fallback tightening snaps blending directly to 0.0.
inline constexpr double kMinFallbackBlendingRadiusRad = 1e-3;

// Maximum blend-halving fallback attempts. The attempt after the last halving
// always tests 0.0 rad.
inline constexpr int kMaxBlendFallbackIterations = 8;

// Builds a structured skill error status with an ExtendedStatus payload. If
// `underlying_status` is a non-OK status, it is attached as context.
absl::Status MakeExecuteGeometricTrajectoryStatus(
    uint32_t code, absl::StatusCode generic_code,
    absl::string_view user_message,
    const absl::Status* underlying_status = nullptr);

// Returns the blend radius for the fallback attempt after `attempt` (0-based).
// Halves `current_blend_rad`, and returns 0.0 when the halved value is below
// `kMinFallbackBlendingRadiusRad` or when `attempt + 1` reaches
// `kMaxBlendFallbackIterations`. So any starting radius reaches 0.0 within
// `kMaxBlendFallbackIterations` halvings.
double NextFallbackBlendingRadius(double current_blend_rad, int attempt);

// Local C++ World snapshot with deserialized collision geometries and resolved
// robot entity ID, ready for `intrinsic::CheckCollisions`.
struct CollisionValidationWorld {
  std::unique_ptr<World> world;
  RobotCollectionsEntityId robot_id =
      RobotCollectionsEntityId(kInvalidEntityId);
  intrinsic_proto::world::CollisionCheckerConfig collision_checker_config;
  std::optional<double> collision_check_spacing_rad;
};

// Downloads Object World objects and collision settings, builds a local
// `intrinsic::World`, and deserializes collision geometries. Returns
// `std::nullopt` if collision checking is disabled in either the world or the
// caller's `caller_collision_settings`. Returns `kJointLimitErrorCode` (10501)
// with `kInvalidArgument` if `collision_check_spacing_rad` is set and is not
// finite and positive.
absl::StatusOr<std::optional<CollisionValidationWorld>>
BuildCollisionValidationWorld(
    const world::ObjectWorldClient& world_client,
    const GeometryLibrary& geometry_library,
    const world::KinematicObject& robot_object,
    const std::optional<intrinsic_proto::world::CollisionSettings>&
        caller_collision_settings,
    std::optional<double> collision_check_spacing_rad = std::nullopt);

// Merges `override_limits` strictly inward against `application_limits`.
// Returns an error tagged with `kJointLimitErrorCode` (10501) on DOF mismatch,
// non-finite/non-positive dynamic limits, or inverted position bounds.
absl::StatusOr<JointLimits> MergeJointLimitsInward(
    const JointLimits& application_limits,
    const std::optional<
        intrinsic_proto::motion_planning::v1::JointLimitsUpdate>&
        override_limits);

struct ParameterizeOptions {
  // Corner blend radius for interior waypoints (radians). Must be >= 0.0.
  double blending_radius_rad = 0.0;

  // Optional caller override merged strictly inward against application limits.
  std::optional<intrinsic_proto::motion_planning::v1::JointLimitsUpdate>
      joint_limits_override;

  // If true and `collision_world` is non-null, halves `blending_radius_rad`
  // down to 0.0 on collision and retries TOPP-RA.
  bool enable_strict_trajectory_fallback = true;

  // Optional collision validation context. Nullptr skips collision validation.
  const CollisionValidationWorld* collision_world = nullptr;
};

struct ParameterizedTrajectoryResult {
  intrinsic_proto::icon::JointTrajectoryPVA trajectory_proto;
  double duration_sec = 0.0;
  bool is_zero_motion = false;
  double final_blending_radius_rad = 0.0;
};

// Validates a geometric joint path, removes duplicate adjacent waypoints,
// runs B-spline smoothing + TOPP-RA under inward-clamped limits, optionally
// runs post-smoothing collision checking with blend-radius tightening fallback,
// and converts the result to `intrinsic_proto::icon::JointTrajectoryPVA`.
//
// Waypoint joints may exceed the effective position limits by up to 1e-4 rad
// to absorb floating-point jitter. Such values are clamped onto the limit.
// Values further outside the limits are rejected.
//
// Returns an error with one of these extended status codes:
//   * `kJointLimitErrorCode` (10501), `kInvalidArgument`: invalid blending
//     radius, invalid application limits or `joint_limits_override`, empty
//     merged position range, empty path, wrong DOF count, non-finite joint
//     value, or a joint outside the position limits.
//   * `kCollisionValidationErrorCode` (10201), `kFailedPrecondition`: the
//     trajectory collides and fallback is disabled or reached 0.0 rad.
//   * `kTimeParameterizationErrorCode` (10601): TOPP-RA failed (`kInternal`)
//     or the sample count exceeds `kMaxTrajectorySamples`
//     (`kResourceExhausted`).
absl::StatusOr<ParameterizedTrajectoryResult> ParameterizeGeometricPath(
    const intrinsic_proto::motion_planning::v1::Path& path,
    const JointLimits& application_limits,
    const ParameterizeOptions& options = {});

}  // namespace intrinsic::skills

#endif  // SRC_SKILLS_EXECUTE_GEOMETRIC_TRAJECTORY_GEOMETRIC_TRAJECTORY_PARAMETERIZER_H_
