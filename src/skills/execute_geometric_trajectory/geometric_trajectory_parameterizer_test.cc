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

#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "absl/status/status.h"
#include "absl/status/status_matchers.h"
#include "absl/status/statusor.h"
#include "gmock/gmock.h"
#include "gtest/gtest.h"
#include "intrinsic/eigenmath/types.h"
#include "intrinsic/icon/proto/joint_space.pb.h"
#include "intrinsic/kinematics/types/dynamic_limits_check_mode.pb.h"
#include "intrinsic/kinematics/types/joint_limits.h"
#include "intrinsic/motion_planning/proto/v1/motion_planning.pb.h"
#include "intrinsic/motion_planning/proto/v1/motion_planning_limits.pb.h"
#include "intrinsic/motion_planning/trajectory_planning/path_refinement/path_refinement_utils.h"
#include "intrinsic/util/path_resolver/path_resolver.h"
#include "intrinsic/util/status/get_extended_status.h"
#include "intrinsic/world/objects/kinematic_object.h"
#include "intrinsic/world/objects/object_world_client.h"
#include "intrinsic/world/proto/collision_settings.pb.h"
#include "intrinsic/world/proto/object_world_service.grpc.pb.h"
#include "intrinsic/world/service/test/world_service_fake.h"

namespace intrinsic::skills {
namespace {

using ::absl_testing::IsOk;
using ::absl_testing::StatusIs;
using ::intrinsic_proto::RepeatedDouble;
using ::intrinsic_proto::motion_planning::v1::JointLimitsUpdate;
using ::intrinsic_proto::motion_planning::v1::Path;
using ::intrinsic_proto::status::ExtendedStatus;
using ::intrinsic_proto::world::CollisionSettings;
using ::intrinsic_proto::world::ObjectWorldService;
using ::testing::HasSubstr;
using ::testing::Optional;
using ::testing::Test;

constexpr char kTestWorldRunfilesPath[] =
    "intrinsic_runtime/intrinsic/world/test_data/"
    "4_robots_cube_object_world.gzf";
constexpr char kTestWorldId[] = "param_test_world";
constexpr char kTestRobotName[] = "agilus_04";
constexpr int kNumDofs = 6;
constexpr double kMargin = intrinsic::topp::kJointConfigEqualityMarginRad;

JointLimits MakeSixDofLimits() {
  return CreateSimpleJointLimits(/*ndof=*/kNumDofs, /*max_position=*/3.14,
                                 /*max_velocity=*/2.0,
                                 /*max_acceleration=*/5.0,
                                 /*max_jerk=*/50.0);
}

Path MakePath(const std::vector<std::vector<double>>& waypoints) {
  Path path;
  for (const auto& wp : waypoints) {
    auto* vec = path.add_waypoints();
    for (double v : wp) {
      vec->add_joints(v);
    }
  }
  return path;
}

std::vector<double> Joint0At(double value) {
  std::vector<double> q(kNumDofs, 0.0);
  q[0] = value;
  return q;
}

void FillRepeated(RepeatedDouble* field, const std::vector<double>& values) {
  for (double v : values) {
    field->add_values(v);
  }
}

std::optional<uint32_t> ExtendedCode(const absl::Status& status) {
  std::optional<ExtendedStatus> es = GetExtendedStatus(status);
  if (!es.has_value()) {
    return std::nullopt;
  }
  return es->status_code().code();
}

std::string ExtendedUserMessage(const absl::Status& status) {
  std::optional<ExtendedStatus> es = GetExtendedStatus(status);
  return es.has_value() ? es->user_report().message() : "";
}

void ExpectJointLimitError(const absl::Status& status) {
  EXPECT_THAT(status, StatusIs(absl::StatusCode::kInvalidArgument));
  EXPECT_THAT(ExtendedCode(status), Optional(kJointLimitErrorCode));
}

TEST(GeometricTrajectoryParameterizerTest, MultiWaypointRespectsLimits) {
  const JointLimits limits = MakeSixDofLimits();
  const Path path = MakePath({
      {0.0, 0.0, 0.0, 0.0, 0.0, 0.0},
      {0.5, -0.3, 0.4, 0.0, 0.2, 0.0},
      {1.0, -0.6, 0.2, 0.3, 0.0, 0.5},
  });

  absl::StatusOr<ParameterizedTrajectoryResult> result =
      ParameterizeGeometricPath(path, limits);
  ASSERT_THAT(result, IsOk());
  EXPECT_FALSE(result->is_zero_motion);
  EXPECT_GT(result->duration_sec, 0.0);
  EXPECT_EQ(result->trajectory_proto.interpolation_type(),
            intrinsic_proto::icon::INTERPOLATION_TYPE_CUBIC_POLYNOMIAL);
  EXPECT_EQ(
      result->trajectory_proto.joint_dynamic_limits_check_mode(),
      intrinsic_proto::DYNAMIC_LIMITS_CHECK_MODE_CHECK_JOINT_ACCELERATION);
  ASSERT_GE(result->trajectory_proto.state_size(), 2);

  for (const auto& state : result->trajectory_proto.state()) {
    for (int j = 0; j < kNumDofs; ++j) {
      EXPECT_LE(std::abs(state.velocity(j)), limits.max_velocity[j] + 1e-3);
      EXPECT_LE(std::abs(state.acceleration(j)),
                limits.max_acceleration[j] + 1e-2);
    }
  }
}

TEST(GeometricTrajectoryParameterizerTest, SingleAndDuplicatePathsZeroMotion) {
  const JointLimits limits = MakeSixDofLimits();
  const Path single = MakePath({{0.1, 0.2, 0.3, 0.4, 0.5, 0.6}});
  absl::StatusOr<ParameterizedTrajectoryResult> single_result =
      ParameterizeGeometricPath(single, limits);
  ASSERT_THAT(single_result, IsOk());
  EXPECT_TRUE(single_result->is_zero_motion);
  EXPECT_DOUBLE_EQ(single_result->duration_sec, 0.0);

  // Adjacent duplicate within 5e-5 rad deduplicates to single point.
  const Path dup = MakePath({
      {0.1, 0.2, 0.3, 0.4, 0.5, 0.6},
      {0.1 + 1e-5, 0.2, 0.3, 0.4, 0.5, 0.6},
  });
  absl::StatusOr<ParameterizedTrajectoryResult> dup_result =
      ParameterizeGeometricPath(dup, limits);
  ASSERT_THAT(dup_result, IsOk());
  EXPECT_TRUE(dup_result->is_zero_motion);
}

// The final waypoint collapses into the last kept waypoint, and the waypoint
// before that sits within the margin of the final waypoint. The kept tail
// waypoint must be dropped so no adjacent pair stays within the margin.
TEST(GeometricTrajectoryParameterizerTest,
     TailReversalDropsKeptWaypointNearFinal) {
  const JointLimits limits = MakeSixDofLimits();
  // B is kept (1.5 margin from A). C collapses into B (0.75 margin), and C is
  // within the margin of A, so the result is zero motion at A.
  const Path short_path = MakePath({
      Joint0At(0.0),
      Joint0At(1.5 * kMargin),
      Joint0At(0.75 * kMargin),
  });
  absl::StatusOr<ParameterizedTrajectoryResult> short_result =
      ParameterizeGeometricPath(short_path, limits);
  ASSERT_THAT(short_result, IsOk());
  EXPECT_TRUE(short_result->is_zero_motion);

  // C is kept (1.5 margin from B). D collapses into C, and D is within the
  // margin of B, so C is dropped and B is followed by the exact final D.
  const double final_joint0 = 0.5 + 0.75 * kMargin;
  const Path long_path = MakePath({
      Joint0At(0.0),
      Joint0At(0.5),
      Joint0At(0.5 + 1.5 * kMargin),
      Joint0At(final_joint0),
  });
  absl::StatusOr<ParameterizedTrajectoryResult> long_result =
      ParameterizeGeometricPath(long_path, limits);
  ASSERT_THAT(long_result, IsOk());
  EXPECT_FALSE(long_result->is_zero_motion);
  ASSERT_GE(long_result->trajectory_proto.state_size(), 2);
  const auto& final_state = *long_result->trajectory_proto.state().rbegin();
  // 1e-6 rad separates D from B, which differ by 0.75 margin (3.75e-5 rad).
  EXPECT_NEAR(final_state.position(0), final_joint0, 1e-6);
}

TEST(GeometricTrajectoryParameterizerTest, CornerBlendingReducesDuration) {
  const JointLimits limits = MakeSixDofLimits();
  const Path path = MakePath({
      {0.0, 0.0, 0.0, 0.0, 0.0, 0.0},
      {0.8, 0.0, 0.0, 0.0, 0.0, 0.0},
      {0.8, 0.8, 0.0, 0.0, 0.0, 0.0},
  });

  ParameterizeOptions sharp_opts;
  sharp_opts.blending_radius_rad = 0.0;
  absl::StatusOr<ParameterizedTrajectoryResult> sharp =
      ParameterizeGeometricPath(path, limits, sharp_opts);
  ASSERT_THAT(sharp, IsOk());

  ParameterizeOptions blended_opts;
  blended_opts.blending_radius_rad = 0.2;
  absl::StatusOr<ParameterizedTrajectoryResult> blended =
      ParameterizeGeometricPath(path, limits, blended_opts);
  ASSERT_THAT(blended, IsOk());
  EXPECT_LT(blended->duration_sec, sharp->duration_sec);
}

TEST(GeometricTrajectoryParameterizerTest, RejectsInvalidPathsWith10501) {
  const JointLimits limits = MakeSixDofLimits();

  // Empty path.
  ExpectJointLimitError(
      ParameterizeGeometricPath(MakePath({}), limits).status());

  // Wrong DOF count.
  ExpectJointLimitError(
      ParameterizeGeometricPath(MakePath({{0.0, 0.0, 0.0}}), limits).status());

  // NaN coordinate.
  ExpectJointLimitError(
      ParameterizeGeometricPath(
          MakePath({{std::numeric_limits<double>::quiet_NaN(), 0, 0, 0, 0, 0}}),
          limits)
          .status());

  // Exceeds position limits.
  ExpectJointLimitError(
      ParameterizeGeometricPath(MakePath({Joint0At(4.0)}), limits).status());
}

TEST(GeometricTrajectoryParameterizerTest,
     RejectsNegativeAndNanBlendingRadius) {
  const Path path = MakePath({Joint0At(0.0), Joint0At(0.2)});
  for (const double blending_radius_rad :
       {-0.1, std::numeric_limits<double>::quiet_NaN()}) {
    SCOPED_TRACE(blending_radius_rad);
    ParameterizeOptions opts;
    opts.blending_radius_rad = blending_radius_rad;
    ExpectJointLimitError(
        ParameterizeGeometricPath(path, MakeSixDofLimits(), opts).status());
  }
}

TEST(GeometricTrajectoryParameterizerTest, MergeJointLimitsClampsInwardOnly) {
  const JointLimits app = MakeSixDofLimits();
  JointLimitsUpdate update;
  for (int j = 0; j < kNumDofs; ++j) {
    // Tighter on joint 0 (0.5 < 2.0), looser on joint 1 (10.0 > 2.0).
    update.mutable_max_velocity()->add_values(j == 0 ? 0.5 : 10.0);
  }

  absl::StatusOr<JointLimits> merged = MergeJointLimitsInward(app, update);
  ASSERT_THAT(merged, IsOk());
  EXPECT_DOUBLE_EQ(merged->max_velocity[0], 0.5);
  EXPECT_DOUBLE_EQ(merged->max_velocity[1], app.max_velocity[1]);
}

TEST(GeometricTrajectoryParameterizerTest,
     MergeJointLimitsClampsPositionAccelerationAndJerkInward) {
  const JointLimits app = MakeSixDofLimits();
  JointLimitsUpdate update;
  // Joint 0 is tighter than the application limits, joint 1 is looser.
  FillRepeated(update.mutable_min_position(),
               {-1.0, -10.0, -3.14, -3.14, -3.14, -3.14});
  FillRepeated(update.mutable_max_position(),
               {1.0, 10.0, 3.14, 3.14, 3.14, 3.14});
  FillRepeated(update.mutable_max_acceleration(),
               {1.0, 100.0, 5.0, 5.0, 5.0, 5.0});
  FillRepeated(update.mutable_max_jerk(),
               {10.0, 1000.0, 50.0, 50.0, 50.0, 50.0});

  absl::StatusOr<JointLimits> merged = MergeJointLimitsInward(app, update);
  ASSERT_THAT(merged, IsOk());
  EXPECT_DOUBLE_EQ(merged->min_position[0], -1.0);
  EXPECT_DOUBLE_EQ(merged->max_position[0], 1.0);
  EXPECT_DOUBLE_EQ(merged->max_acceleration[0], 1.0);
  EXPECT_DOUBLE_EQ(merged->max_jerk[0], 10.0);
  EXPECT_DOUBLE_EQ(merged->min_position[1], app.min_position[1]);
  EXPECT_DOUBLE_EQ(merged->max_position[1], app.max_position[1]);
  EXPECT_DOUBLE_EQ(merged->max_acceleration[1], app.max_acceleration[1]);
  EXPECT_DOUBLE_EQ(merged->max_jerk[1], app.max_jerk[1]);
}

TEST(GeometricTrajectoryParameterizerTest,
     MergeJointLimitsRejectsEmptyPositionRangeWith10501) {
  JointLimitsUpdate update;
  FillRepeated(update.mutable_min_position(),
               {1.0, -3.0, -3.0, -3.0, -3.0, -3.0});
  FillRepeated(update.mutable_max_position(), {0.5, 3.0, 3.0, 3.0, 3.0, 3.0});
  ExpectJointLimitError(
      MergeJointLimitsInward(MakeSixDofLimits(), update).status());
}

TEST(GeometricTrajectoryParameterizerTest,
     MergeJointLimitsRejectsInvalidOverrideValuesWith10501) {
  const JointLimits app = MakeSixDofLimits();
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();

  JointLimitsUpdate wrong_size;
  FillRepeated(wrong_size.mutable_max_velocity(), {1.0, 1.0, 1.0});
  ExpectJointLimitError(MergeJointLimitsInward(app, wrong_size).status());

  JointLimitsUpdate nan_value;
  FillRepeated(nan_value.mutable_max_acceleration(),
               {1.0, nan, 1.0, 1.0, 1.0, 1.0});
  ExpectJointLimitError(MergeJointLimitsInward(app, nan_value).status());

  JointLimitsUpdate inf_position;
  FillRepeated(inf_position.mutable_min_position(),
               {-inf, -1.0, -1.0, -1.0, -1.0, -1.0});
  ExpectJointLimitError(MergeJointLimitsInward(app, inf_position).status());

  JointLimitsUpdate zero_jerk;
  FillRepeated(zero_jerk.mutable_max_jerk(), {1.0, 1.0, 0.0, 1.0, 1.0, 1.0});
  ExpectJointLimitError(MergeJointLimitsInward(app, zero_jerk).status());

  JointLimitsUpdate negative_velocity;
  FillRepeated(negative_velocity.mutable_max_velocity(),
               {1.0, 1.0, 1.0, 1.0, 1.0, -1.0});
  ExpectJointLimitError(
      MergeJointLimitsInward(app, negative_velocity).status());
}

TEST(GeometricTrajectoryParameterizerTest,
     FallbackScheduleReachesZeroWithinMaxIterations) {
  for (const double initial_blend_rad : {1e-3, 0.1, 0.256, 1.0, 100.0}) {
    SCOPED_TRACE(initial_blend_rad);
    double blend_rad = initial_blend_rad;
    int attempt = 0;
    while (blend_rad > 0.0 && attempt < kMaxBlendFallbackIterations) {
      const double next_blend_rad =
          NextFallbackBlendingRadius(blend_rad, attempt);
      EXPECT_LT(next_blend_rad, blend_rad);
      blend_rad = next_blend_rad;
      ++attempt;
    }
    EXPECT_DOUBLE_EQ(blend_rad, 0.0);
    EXPECT_LE(attempt, kMaxBlendFallbackIterations);
  }
  // 0.256 halves to 0.002 by attempt 7, then snaps to 0.0 at the last halving.
  EXPECT_DOUBLE_EQ(NextFallbackBlendingRadius(0.004, 6), 0.002);
  EXPECT_DOUBLE_EQ(
      NextFallbackBlendingRadius(0.002, kMaxBlendFallbackIterations - 1), 0.0);
  EXPECT_DOUBLE_EQ(NextFallbackBlendingRadius(1.5e-3, 0), 0.0);
}

class GeometricTrajectoryParameterizerWorldTest : public Test {
 protected:
  void SetUp() override {
    absl::StatusOr<std::unique_ptr<FakeWorldService>> fake_world =
        FakeWorldService::Create();
    ASSERT_THAT(fake_world, IsOk());
    fake_world_ = *std::move(fake_world);
    ASSERT_THAT(fake_world_->AddWorldFromFile(
                    kTestWorldId, PathResolver::ResolveRunfilesPathForTest(
                                      kTestWorldRunfilesPath)),
                IsOk());
    std::shared_ptr<ObjectWorldService::StubInterface> stub(
        fake_world_->NewObjectStub());
    world_client_ =
        std::make_unique<world::ObjectWorldClient>(kTestWorldId, stub);
    absl::StatusOr<world::KinematicObject> robot =
        world_client_->GetKinematicObject(WorldObjectName(kTestRobotName));
    ASSERT_THAT(robot, IsOk());
    robot_.emplace(*std::move(robot));
    const eigenmath::VectorXd q = robot_->JointPositions();
    start_.assign(q.data(), q.data() + q.size());
  }

  absl::StatusOr<std::optional<CollisionValidationWorld>> BuildWorld(
      const std::optional<CollisionSettings>& caller_settings = std::nullopt,
      std::optional<double> spacing_rad = std::nullopt) {
    return BuildCollisionValidationWorld(*world_client_,
                                         *fake_world_->GetGeometryLibrary(),
                                         *robot_, caller_settings, spacing_rad);
  }

  // Pitches the agilus_04 shoulder forward into the table/cube (tuned against
  // 4_robots_cube_object_world).
  std::vector<double> CollidingPose() const {
    std::vector<double> colliding = start_;
    colliding[1] = 0.45;
    colliding[2] = 2.0;
    return colliding;
  }

  std::unique_ptr<FakeWorldService> fake_world_;
  std::unique_ptr<world::ObjectWorldClient> world_client_;
  std::optional<world::KinematicObject> robot_;
  std::vector<double> start_;
};

TEST_F(GeometricTrajectoryParameterizerWorldTest,
       CollisionValidationAndDisableShortCircuit) {
  // Disabling collision checking returns std::nullopt without error.
  CollisionSettings disabled;
  disabled.set_disable_collision_checking(true);
  absl::StatusOr<std::optional<CollisionValidationWorld>> disabled_world =
      BuildWorld(disabled);
  ASSERT_THAT(disabled_world, IsOk());
  EXPECT_FALSE(disabled_world->has_value());

  // Enabled collision world deserializes meshes and validates a path.
  absl::StatusOr<std::optional<CollisionValidationWorld>> collision_world =
      BuildWorld();
  ASSERT_THAT(collision_world, IsOk());
  ASSERT_TRUE(collision_world->has_value());

  std::vector<double> nearby = start_;
  nearby[0] += 0.05;
  ParameterizeOptions opts;
  opts.blending_radius_rad = 0.0;
  opts.collision_world = &(**collision_world);
  EXPECT_THAT(ParameterizeGeometricPath(MakePath({start_, nearby}),
                                        MakeSixDofLimits(), opts),
              IsOk());

  // Driving into the table fails with 10201 when fallback cannot resolve it.
  opts.enable_strict_trajectory_fallback = true;
  opts.blending_radius_rad = 0.1;
  absl::StatusOr<ParameterizedTrajectoryResult> colliding_result =
      ParameterizeGeometricPath(MakePath({start_, CollidingPose()}),
                                MakeSixDofLimits(), opts);
  EXPECT_THAT(colliding_result,
              StatusIs(absl::StatusCode::kFailedPrecondition));
  EXPECT_THAT(ExtendedCode(colliding_result.status()),
              Optional(kCollisionValidationErrorCode));
}

// A starting blend radius >= 0.256 rad must still test 0.0 rad before the
// fallback runs out of attempts, so the final error is the collision check
// failure and not the exhausted-fallback error.
TEST_F(GeometricTrajectoryParameterizerWorldTest,
       LargeStartingBlendFallbackTestsZeroBlend) {
  absl::StatusOr<std::optional<CollisionValidationWorld>> collision_world =
      BuildWorld();
  ASSERT_THAT(collision_world, IsOk());
  ASSERT_TRUE(collision_world->has_value());

  for (const double initial_blend_rad : {0.256, 1.0}) {
    SCOPED_TRACE(initial_blend_rad);
    ParameterizeOptions opts;
    opts.collision_world = &(**collision_world);
    opts.enable_strict_trajectory_fallback = true;
    opts.blending_radius_rad = initial_blend_rad;
    absl::StatusOr<ParameterizedTrajectoryResult> result =
        ParameterizeGeometricPath(MakePath({start_, CollidingPose()}),
                                  MakeSixDofLimits(), opts);
    EXPECT_THAT(result, StatusIs(absl::StatusCode::kFailedPrecondition));
    EXPECT_THAT(ExtendedCode(result.status()),
                Optional(kCollisionValidationErrorCode));
    EXPECT_THAT(ExtendedUserMessage(result.status()),
                HasSubstr("failed collision check"));
  }
}

TEST_F(GeometricTrajectoryParameterizerWorldTest,
       DisabledFallbackFailsOnFirstCollision) {
  absl::StatusOr<std::optional<CollisionValidationWorld>> collision_world =
      BuildWorld();
  ASSERT_THAT(collision_world, IsOk());
  ASSERT_TRUE(collision_world->has_value());

  ParameterizeOptions opts;
  opts.collision_world = &(**collision_world);
  opts.enable_strict_trajectory_fallback = false;
  opts.blending_radius_rad = 0.1;
  absl::StatusOr<ParameterizedTrajectoryResult> result =
      ParameterizeGeometricPath(MakePath({start_, CollidingPose()}),
                                MakeSixDofLimits(), opts);
  EXPECT_THAT(result, StatusIs(absl::StatusCode::kFailedPrecondition));
  EXPECT_THAT(ExtendedCode(result.status()),
              Optional(kCollisionValidationErrorCode));
  EXPECT_THAT(ExtendedUserMessage(result.status()),
              HasSubstr("failed collision check"));
}

TEST_F(GeometricTrajectoryParameterizerWorldTest,
       InvalidCollisionCheckSpacingReturns10501) {
  for (const double spacing_rad :
       {-0.01, 0.0, std::numeric_limits<double>::quiet_NaN(),
        std::numeric_limits<double>::infinity()}) {
    SCOPED_TRACE(spacing_rad);
    ExpectJointLimitError(
        BuildWorld(/*caller_settings=*/std::nullopt, spacing_rad).status());
  }
}

}  // namespace
}  // namespace intrinsic::skills
