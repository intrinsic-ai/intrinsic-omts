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

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "absl/status/status.h"
#include "absl/status/status_matchers.h"
#include "absl/status/statusor.h"
#include "absl/strings/string_view.h"
#include "absl/synchronization/notification.h"
#include "absl/time/time.h"
#include "absl/types/span.h"
#include "gmock/gmock.h"
#include "grpcpp/channel.h"
#include "gtest/gtest.h"
#include "intrinsic/eigenmath/types.h"
#include "intrinsic/icon/actions/trajectory_tracking_action_info.h"
#include "intrinsic/icon/cc_client/testing/rtcl_controller_fake_robot_connection.h"
#include "intrinsic/icon/cc_client/testing/rtcl_controller_fake_session.h"
#include "intrinsic/icon/common/builtins.h"
#include "intrinsic/icon/common/id_types.h"
#include "intrinsic/icon/equipment/resolved_dependency_utils.h"
#include "intrinsic/icon/proto/joint_space.pb.h"
#include "intrinsic/icon/proto/part_status.pb.h"
#include "intrinsic/icon/proto/v1/condition_types.pb.h"
#include "intrinsic/icon/proto/v1/service.pb.h"
#include "intrinsic/icon/proto/v1/types.pb.h"
#include "intrinsic/icon/server/testing/in_process_server.h"
#include "intrinsic/kinematics/types/dynamic_limits_check_mode.pb.h"
#include "intrinsic/kinematics/types/joint_limits.h"
#include "intrinsic/skills/cc/skill_canceller.h"
#include "intrinsic/skills/cc/skill_interface.h"
#include "intrinsic/skills/testing/skill_test_utils.h"
#include "intrinsic/util/grpc/channel_interface.h"
#include "intrinsic/util/path_resolver/path_resolver.h"
#include "intrinsic/util/status/get_extended_status.h"
#include "intrinsic/util/status/status_macros.h"
#include "intrinsic/util/thread/thread.h"
#include "intrinsic/world/objects/kinematic_object.h"
#include "intrinsic/world/objects/object_world_client.h"
#include "intrinsic/world/proto/object_world_refs.pb.h"
#include "intrinsic/world/proto/object_world_service.grpc.pb.h"
#include "intrinsic/world/proto/object_world_updates.pb.h"
#include "intrinsic/world/service/test/world_service_fake.h"
#include "src/skills/execute_geometric_trajectory/execute_geometric_trajectory.pb.h"
#include "src/skills/execute_geometric_trajectory/geometric_trajectory_parameterizer.h"

namespace intrinsic::skills {
namespace {

using ::absl_testing::IsOk;
using ::absl_testing::StatusIs;
using ::intrinsic_proto::assets::v1::ResolvedDependency;
using ::intrinsic_proto::icon::v1::Comparison;
using ::intrinsic_proto::icon::v1::GetStatusResponse;
using ::intrinsic_proto::icon::v1::PartConfig;
using ::intrinsic_proto::skills::ExecuteGeometricTrajectoryParams;
using ::intrinsic_proto::skills::ExecuteGeometricTrajectoryReturnValue;
using ::intrinsic_proto::skills::Footprint;
using ::intrinsic_proto::skills::ObjectWorldReservation;
using ::intrinsic_proto::status::ExtendedStatus;
using ::intrinsic_proto::world::ObjectWorldService;
using ::intrinsic_proto::world::ObjectWorldUpdate;
using ::testing::Optional;
using ::testing::Test;

constexpr char kTestWorldRunfilesPath[] =
    "intrinsic_runtime/intrinsic/world/test_data/"
    "4_robots_cube_object_world.gzf";
constexpr char kTestWorldId[] = "exec_skill_test_world";
constexpr char kTestRobotName[] = "agilus_04";
constexpr char kTestIconArmPart[] = "robot_arm";

// Public ChannelInterface wrapper over an in-process gRPC channel.
class GrpcChannelAdapter final : public ChannelInterface {
 public:
  explicit GrpcChannelAdapter(std::shared_ptr<grpc::Channel> channel)
      : channel_(std::move(channel)) {}

  std::shared_ptr<grpc::Channel> GetChannel() const override {
    return channel_;
  }

 private:
  std::shared_ptr<grpc::Channel> channel_;
};

// Public PreviewContext delegate that records RecordWorldUpdate calls without
// depending on private PreviewContextImpl.
class RecordingPreviewContext final : public PreviewContext {
 public:
  struct RecordedUpdate {
    ObjectWorldUpdate update;
    absl::Duration elapsed;
    absl::Duration duration;
  };

  explicit RecordingPreviewContext(std::unique_ptr<PreviewContext> delegate)
      : delegate_(std::move(delegate)) {}

  absl::string_view context_id() const override {
    return delegate_->context_id();
  }
  SkillCanceller& canceller() const override { return delegate_->canceller(); }
  const SkillLoggingContext& logging_context() const override {
    return delegate_->logging_context();
  }
  motion_planning::MotionPlannerClient& motion_planner() override {
    return delegate_->motion_planner();
  }
  world::ObjectWorldClient& object_world() override {
    return delegate_->object_world();
  }
  GeometryLibrary& geometry_library() const override {
    return delegate_->geometry_library();
  }
  absl::StatusOr<world::Frame> GetFrameForEquipment(
      absl::string_view equipment_name, absl::string_view frame_name) override {
    return delegate_->GetFrameForEquipment(equipment_name, frame_name);
  }
  absl::StatusOr<world::KinematicObject> GetKinematicObjectForEquipment(
      absl::string_view equipment_name) override {
    return delegate_->GetKinematicObjectForEquipment(equipment_name);
  }
  absl::StatusOr<world::WorldObject> GetObjectForEquipment(
      absl::string_view equipment_name) override {
    return delegate_->GetObjectForEquipment(equipment_name);
  }
  absl::Status RecordWorldUpdate(const ObjectWorldUpdate& update,
                                 absl::Duration elapsed,
                                 absl::Duration duration) override {
    updates_.push_back({update, elapsed, duration});
    return delegate_->RecordWorldUpdate(update, elapsed, duration);
  }

  const std::vector<RecordedUpdate>& recorded_updates() const {
    return updates_;
  }

 private:
  // Satisfies private pure-virtual on PreviewContext; unused in tests.
  EquipmentPack& equipment() override { return empty_equipment_; }

  std::unique_ptr<PreviewContext> delegate_;
  EquipmentPack empty_equipment_;
  std::vector<RecordedUpdate> updates_;
};

GetStatusResponse MakeRobotStatus(const std::vector<double>& positions) {
  GetStatusResponse status;
  auto& part = (*status.mutable_part_status())[kTestIconArmPart];
  for (double p : positions) {
    auto* js = part.add_joint_states();
    js->set_position_sensed(p);
    js->set_position_commanded_last_cycle(p);
  }
  return status;
}

std::optional<uint32_t> ExtendedCode(const absl::Status& status) {
  std::optional<ExtendedStatus> es = GetExtendedStatus(status);
  if (!es.has_value()) {
    return std::nullopt;
  }
  return es->status_code().code();
}

class ExecuteGeometricTrajectoryTest : public Test {
 protected:
  void SetUp() override {
    ASSERT_OK_AND_ASSIGN(fake_world_, FakeWorldService::Create());
    ASSERT_THAT(fake_world_->AddWorldFromFile(
                    kTestWorldId, PathResolver::ResolveRunfilesPathForTest(
                                      kTestWorldRunfilesPath)),
                IsOk());
    object_world_stub_ = std::shared_ptr<ObjectWorldService::StubInterface>(
        fake_world_->NewObjectStub());
    world_client_ = std::make_unique<world::ObjectWorldClient>(
        kTestWorldId, object_world_stub_);
    skill_test_factory_ =
        std::make_unique<SkillTestFactory>(fake_world_->GetGeometryLibrary());

    ASSERT_OK_AND_ASSIGN(
        const world::KinematicObject robot,
        world_client_->GetKinematicObject(WorldObjectName(kTestRobotName)));
    const eigenmath::VectorXd q = robot.JointPositions();
    initial_joints_.assign(q.data(), q.data() + q.size());
  }

  // Starts an in-process fake ICON server backed by
  // RtclControllerFakeRobotConnection and returns a skill instance bound to it.
  absl::StatusOr<std::unique_ptr<ExecuteGeometricTrajectory>>
  MakeSkillWithFakeIcon(
      const std::vector<double>& initial_icon_joints,
      absl::Span<const icon::SessionWill> session_behaviors,
      icon::RtclControllerFakeSession::ValidationMode validation_mode =
          icon::RtclControllerFakeSession::ValidationMode::kNice,
      std::optional<JointLimits> custom_app_limits = std::nullopt) {
    const JointLimits sys_limits = CreateSimpleJointLimits(
        /*ndof=*/6, /*max_position=*/3.14, /*max_velocity=*/4.0,
        /*max_acceleration=*/20.0, /*max_jerk=*/100.0);
    const JointLimits app_limits = custom_app_limits.value_or(
        CreateSimpleJointLimits(/*ndof=*/6, /*max_position=*/3.14,
                                /*max_velocity=*/2.0,
                                /*max_acceleration=*/10.0,
                                /*max_jerk=*/50.0));
    INTR_ASSIGN_OR_RETURN(std::vector<PartConfig> part_configs,
                          icon::DefaultPartConfigs(sys_limits, app_limits));
    for (PartConfig& cfg : part_configs) {
      if (cfg.name() == kTestIconArmPart) {
        cfg.set_part_type_name(std::string(icon::kHalArmPartTypeName));
        cfg.set_hardware_resource_name(kTestRobotName);
      }
    }

    INTR_ASSIGN_OR_RETURN(
        fake_icon_conn_,
        icon::RtclControllerFakeRobotConnection::Create(
            "test_icon", validation_mode, MakeRobotStatus(initial_icon_joints),
            part_configs, session_behaviors));
    fake_icon_server_ = std::make_unique<icon::InProcessApplicationLayerServer>(
        *fake_icon_conn_,
        icon::InProcessApplicationLayerServer::DefaultOptions());

    auto channel =
        std::make_shared<GrpcChannelAdapter>(fake_icon_server_->GetChannel());
    return std::make_unique<ExecuteGeometricTrajectory>(
        [channel](
            const ResolvedDependency&,
            absl::Duration) -> absl::StatusOr<icon::IconResolvedDependency> {
          icon::IconResolvedDependency dep;
          dep.channel = channel;
          dep.parts[std::string(icon::kHalArmPartTypeName)][kTestIconArmPart] =
              kTestRobotName;
          return dep;
        });
  }

  ExecuteGeometricTrajectoryParams MakeParams(
      const std::vector<std::vector<double>>& waypoints) {
    ExecuteGeometricTrajectoryParams params;
    params.mutable_arm_part()->mutable_by_name()->set_object_name(
        kTestRobotName);
    for (const auto& wp : waypoints) {
      auto* vec = params.mutable_path()->add_waypoints();
      for (double v : wp) {
        vec->add_joints(v);
      }
    }
    return params;
  }

  std::unique_ptr<ExecuteContext> MakeExecuteContext(
      SkillCanceller* canceller = nullptr) {
    return skill_test_factory_->MakeExecuteContext({
        .canceller = canceller,
        .world_id = kTestWorldId,
        .object_world_service = object_world_stub_,
    });
  }

  std::unique_ptr<RecordingPreviewContext> MakeRecordingPreviewContext() {
    return std::make_unique<RecordingPreviewContext>(
        skill_test_factory_->MakePreviewContext({
            .world_id = kTestWorldId,
            .object_world_service = object_world_stub_,
        }));
  }

  std::vector<double> OffsetJoint0(double delta) const {
    std::vector<double> q = initial_joints_;
    q[0] += delta;
    return q;
  }

  // Robot pose that drives agilus_04 into the table/cube in the test world.
  std::vector<double> CollidingPose(const std::vector<double>& start) const {
    std::vector<double> colliding = start;
    colliding[1] = 0.45;
    colliding[2] = 2.0;
    return colliding;
  }

  double SyncedJoint0() const {
    absl::StatusOr<world::KinematicObject> robot =
        world_client_->GetKinematicObject(WorldObjectName(kTestRobotName));
    EXPECT_THAT(robot, IsOk());
    return robot.ok() ? robot->JointPositions()[0]
                      : std::numeric_limits<double>::quiet_NaN();
  }

  std::unique_ptr<FakeWorldService> fake_world_;
  std::shared_ptr<ObjectWorldService::StubInterface> object_world_stub_;
  std::unique_ptr<world::ObjectWorldClient> world_client_;
  std::unique_ptr<SkillTestFactory> skill_test_factory_;
  std::unique_ptr<icon::RtclControllerFakeRobotConnection> fake_icon_conn_;
  std::unique_ptr<icon::InProcessApplicationLayerServer> fake_icon_server_;
  std::vector<double> initial_joints_;
};

// Normal multi-waypoint execution succeeds and syncs Object World.
TEST_F(ExecuteGeometricTrajectoryTest, ExecuteNormalPathSucceedsAndSyncsWorld) {
  const std::vector<double> goal = OffsetJoint0(0.3);
  bool verified_trajectory = false;

  icon::SessionWill session_will;
  session_will
      .OnAction(
          icon::ActionInstanceId(0),
          icon::ActionWill()
              .ExpectParameter<icon::TrajectoryTrackingActionInfo::FixedParams>(
                  [&verified_trajectory](const auto& fixed_params) {
                    const auto& traj = fixed_params.trajectory();
                    EXPECT_EQ(traj.interpolation_type(),
                              intrinsic_proto::icon::
                                  INTERPOLATION_TYPE_CUBIC_POLYNOMIAL);
                    EXPECT_EQ(
                        traj.joint_dynamic_limits_check_mode(),
                        intrinsic_proto::
                            DYNAMIC_LIMITS_CHECK_MODE_CHECK_JOINT_ACCELERATION);
                    EXPECT_GE(traj.state_size(), 2);
                    verified_trajectory = true;
                    return absl::OkStatus();
                  })
              .SetRobotStatus(MakeRobotStatus(goal))
              .ReportStateVariables(
                  {{icon::TrajectoryTrackingActionInfo::kIsSettled, true},
                   {icon::kIsDone, true}}))
      .OnAction(
          icon::ActionInstanceId(1),
          icon::ActionWill().ReportStateVariables({{icon::kIsDone, true}}));

  ASSERT_OK_AND_ASSIGN(std::unique_ptr<ExecuteGeometricTrajectory> skill,
                       MakeSkillWithFakeIcon(initial_joints_, {session_will}));
  const ExecuteGeometricTrajectoryParams params =
      MakeParams({initial_joints_, OffsetJoint0(0.15), goal});
  auto request = skill_test_factory_->MakeExecuteRequest(params);
  auto context = MakeExecuteContext();

  ASSERT_OK_AND_ASSIGN(const ExecuteGeometricTrajectoryReturnValue result,
                       ExecuteSkill<ExecuteGeometricTrajectoryReturnValue>(
                           *skill, request, *context));
  EXPECT_TRUE(verified_trajectory);
  EXPECT_FALSE(result.stopped_on_signal());
  EXPECT_GT(result.trajectory_duration_sec(), 0.0);
  EXPECT_NEAR(SyncedJoint0(), goal[0], 1e-6);
}

// Zero-motion path short-circuits without opening an ICON session.
TEST_F(ExecuteGeometricTrajectoryTest,
       ExecuteZeroMotionShortCircuitsWithoutSession) {
  // Strict mode with zero expected sessions fails if StartSession is called.
  ASSERT_OK_AND_ASSIGN(
      std::unique_ptr<ExecuteGeometricTrajectory> skill,
      MakeSkillWithFakeIcon(
          initial_joints_, /*session_behaviors=*/{},
          icon::RtclControllerFakeSession::ValidationMode::kStrict));
  const ExecuteGeometricTrajectoryParams params = MakeParams({initial_joints_});
  auto request = skill_test_factory_->MakeExecuteRequest(params);
  auto context = MakeExecuteContext();

  ASSERT_OK_AND_ASSIGN(const ExecuteGeometricTrajectoryReturnValue result,
                       ExecuteSkill<ExecuteGeometricTrajectoryReturnValue>(
                           *skill, request, *context));
  EXPECT_FALSE(result.stopped_on_signal());
  EXPECT_DOUBLE_EQ(result.trajectory_duration_sec(), 0.0);
}

// Live ICON start drift > 0.1 rad returns structured error code 10101.
TEST_F(ExecuteGeometricTrajectoryTest, ExecuteRejectsStartDriftWith10101) {
  ASSERT_OK_AND_ASSIGN(
      std::unique_ptr<ExecuteGeometricTrajectory> skill,
      MakeSkillWithFakeIcon(initial_joints_, /*session_behaviors=*/{}));
  const ExecuteGeometricTrajectoryParams params =
      MakeParams({OffsetJoint0(0.25), OffsetJoint0(0.45)});
  auto request = skill_test_factory_->MakeExecuteRequest(params);
  auto context = MakeExecuteContext();

  absl::Status status = ExecuteSkill(*skill, request, *context);
  EXPECT_THAT(status, StatusIs(absl::StatusCode::kFailedPrecondition));
  EXPECT_THAT(ExtendedCode(status), Optional(kStartPositionDriftErrorCode));
}

// Small drift within tolerance (<= 0.1 rad) succeeds.
TEST_F(ExecuteGeometricTrajectoryTest, ExecuteAllowsDriftWithinTolerance) {
  const std::vector<double> goal = OffsetJoint0(0.25);
  icon::SessionWill session_will;
  session_will
      .OnAction(icon::ActionInstanceId(0),
                icon::ActionWill()
                    .SetRobotStatus(MakeRobotStatus(goal))
                    .ReportStateVariables(
                        {{icon::TrajectoryTrackingActionInfo::kIsSettled, true},
                         {icon::kIsDone, true}}))
      .OnAction(
          icon::ActionInstanceId(1),
          icon::ActionWill().ReportStateVariables({{icon::kIsDone, true}}));

  ASSERT_OK_AND_ASSIGN(std::unique_ptr<ExecuteGeometricTrajectory> skill,
                       MakeSkillWithFakeIcon(initial_joints_, {session_will}));
  // 0.05 rad drift is within the 0.1 rad default tolerance.
  const ExecuteGeometricTrajectoryParams params =
      MakeParams({OffsetJoint0(0.05), goal});
  auto request = skill_test_factory_->MakeExecuteRequest(params);
  auto context = MakeExecuteContext();

  EXPECT_THAT(ExecuteSkill(*skill, request, *context), IsOk());
}

// Invalid / empty / NaN / out-of-limits paths return code 10501.
TEST_F(ExecuteGeometricTrajectoryTest, ExecuteRejectsInvalidPathWith10501) {
  ASSERT_OK_AND_ASSIGN(
      std::unique_ptr<ExecuteGeometricTrajectory> skill,
      MakeSkillWithFakeIcon(initial_joints_, /*session_behaviors=*/{}));
  auto context = MakeExecuteContext();

  // Empty path.
  const ExecuteGeometricTrajectoryParams empty_params = MakeParams({});
  absl::Status empty_status = ExecuteSkill(
      *skill, skill_test_factory_->MakeExecuteRequest(empty_params), *context);
  EXPECT_THAT(empty_status, StatusIs(absl::StatusCode::kInvalidArgument));
  EXPECT_THAT(ExtendedCode(empty_status), Optional(kJointLimitErrorCode));

  // NaN in second waypoint.
  std::vector<double> nan_wp = initial_joints_;
  nan_wp[2] = std::numeric_limits<double>::quiet_NaN();
  const ExecuteGeometricTrajectoryParams nan_params =
      MakeParams({initial_joints_, nan_wp});
  absl::Status nan_status = ExecuteSkill(
      *skill, skill_test_factory_->MakeExecuteRequest(nan_params), *context);
  EXPECT_THAT(nan_status, StatusIs(absl::StatusCode::kInvalidArgument));
  EXPECT_THAT(ExtendedCode(nan_status), Optional(kJointLimitErrorCode));

  // Waypoint exceeding joint position limits.
  std::vector<double> oob_wp = initial_joints_;
  oob_wp[0] = 5.0;
  const ExecuteGeometricTrajectoryParams oob_params =
      MakeParams({initial_joints_, oob_wp});
  absl::Status oob_status = ExecuteSkill(
      *skill, skill_test_factory_->MakeExecuteRequest(oob_params), *context);
  EXPECT_THAT(oob_status, StatusIs(absl::StatusCode::kInvalidArgument));
  EXPECT_THAT(ExtendedCode(oob_status), Optional(kJointLimitErrorCode));
}

// joint_limits_override clamps strictly inward against ICON limits.
TEST_F(ExecuteGeometricTrajectoryTest, ExecuteClampsJointLimitsOverrideInward) {
  const std::vector<double> goal = OffsetJoint0(0.4);
  double max_vel_observed = 0.0;

  icon::SessionWill session_will;
  session_will
      .OnAction(
          icon::ActionInstanceId(0),
          icon::ActionWill()
              .ExpectParameter<icon::TrajectoryTrackingActionInfo::FixedParams>(
                  [&max_vel_observed](const auto& fixed_params) {
                    for (const auto& s : fixed_params.trajectory().state()) {
                      max_vel_observed =
                          std::max(max_vel_observed, std::abs(s.velocity(0)));
                    }
                    return absl::OkStatus();
                  })
              .SetRobotStatus(MakeRobotStatus(goal))
              .ReportStateVariables(
                  {{icon::TrajectoryTrackingActionInfo::kIsSettled, true},
                   {icon::kIsDone, true}}))
      .OnAction(
          icon::ActionInstanceId(1),
          icon::ActionWill().ReportStateVariables({{icon::kIsDone, true}}));

  ASSERT_OK_AND_ASSIGN(std::unique_ptr<ExecuteGeometricTrajectory> skill,
                       MakeSkillWithFakeIcon(initial_joints_, {session_will}));
  ExecuteGeometricTrajectoryParams params = MakeParams({initial_joints_, goal});
  for (int j = 0; j < 6; ++j) {
    // Tighter cap (0.4 rad/s) on joint 0, excessively high cap (100) on others.
    params.mutable_joint_limits_override()->mutable_max_velocity()->add_values(
        j == 0 ? 0.4 : 100.0);
  }

  auto request = skill_test_factory_->MakeExecuteRequest(params);
  auto context = MakeExecuteContext();
  ASSERT_THAT(ExecuteSkill(*skill, request, *context), IsOk());
  EXPECT_LE(max_vel_observed, 0.4 + 1e-3);
}

// Post-smoothing collision validation rejects a colliding path with 10201 and
// still syncs Object World via absl::Cleanup.
TEST_F(ExecuteGeometricTrajectoryTest,
       ExecuteCollisionValidationFailsWith10201AndSyncsWorld) {
  const std::vector<double> start_pose = OffsetJoint0(0.02);
  ASSERT_OK_AND_ASSIGN(
      std::unique_ptr<ExecuteGeometricTrajectory> skill,
      MakeSkillWithFakeIcon(start_pose, /*session_behaviors=*/{}));

  ExecuteGeometricTrajectoryParams params =
      MakeParams({start_pose, CollidingPose(start_pose)});
  params.set_blending_radius_rad(0.05);
  params.set_enable_collision_validation(true);
  params.set_enable_strict_trajectory_fallback(true);

  auto request = skill_test_factory_->MakeExecuteRequest(params);
  auto context = MakeExecuteContext();
  absl::Status status = ExecuteSkill(*skill, request, *context);
  EXPECT_THAT(status, StatusIs(absl::StatusCode::kFailedPrecondition));
  EXPECT_THAT(ExtendedCode(status), Optional(kCollisionValidationErrorCode));
  EXPECT_NEAR(SyncedJoint0(), start_pose[0], 1e-6);
}

// Cooperative cancellation triggers intrinsic.stop, returns CancelledError, and
// syncs the intermediate sensed pose to Object World.
TEST_F(ExecuteGeometricTrajectoryTest, ExecuteCancellationViaIntrinsicStop) {
  const std::vector<double> mid_pose = OffsetJoint0(0.12);
  absl::Notification tracking_started;
  std::once_flag tracking_started_once;
  std::atomic<bool> execute_exited{false};
  // Both the ICON action thread and the test thread may notify, so guard
  // Notify() against double calls.
  auto notify_tracking_started = [&tracking_started, &tracking_started_once]() {
    std::call_once(tracking_started_once,
                   [&tracking_started]() { tracking_started.Notify(); });
  };

  icon::SessionWill session_will;
  session_will
      .OnAction(icon::ActionInstanceId(0),
                icon::ActionWill().OnStart(notify_tracking_started))
      .OnAction(icon::ActionInstanceId(1),
                icon::ActionWill()
                    .SetRobotStatus(MakeRobotStatus(mid_pose))
                    .ReportStateVariables({{icon::kIsDone, true}}));

  ASSERT_OK_AND_ASSIGN(std::unique_ptr<ExecuteGeometricTrajectory> skill,
                       MakeSkillWithFakeIcon(initial_joints_, {session_will}));
  const ExecuteGeometricTrajectoryParams params =
      MakeParams({initial_joints_, OffsetJoint0(0.4)});
  auto request = skill_test_factory_->MakeExecuteRequest(params);

  SkillCancellationManager canceller(absl::Seconds(10));
  auto context = MakeExecuteContext(&canceller);

  Thread cancel_thread([&canceller, &tracking_started, &execute_exited]() {
    tracking_started.WaitForNotification();
    if (execute_exited.load()) {
      return;
    }
    EXPECT_THAT(canceller.WaitForReady(), IsOk());
    EXPECT_THAT(canceller.Cancel(), IsOk());
  });

  absl::Status status = ExecuteSkill(*skill, request, *context);
  execute_exited.store(true);
  notify_tracking_started();
  cancel_thread.join();

  EXPECT_TRUE(absl::IsCancelled(status));
  EXPECT_NEAR(SyncedJoint0(), mid_pose[0], 1e-6);
}

// move_until_signal_condition stops early and returns stopped_on_signal=true.
TEST_F(ExecuteGeometricTrajectoryTest, ExecuteStopsEarlyOnSignalCondition) {
  const std::vector<double> stop_pose = OffsetJoint0(0.18);

  icon::SessionWill session_will;
  session_will
      .OnAction(
          icon::ActionInstanceId(0),
          icon::ActionWill()
              .SetRobotStatus(MakeRobotStatus(stop_pose))
              .ReportStateVariables(
                  {{icon::TrajectoryTrackingActionInfo::kTrajectoryProgress,
                    0.6},
                   {icon::TrajectoryTrackingActionInfo::kIsSettled, true},
                   {icon::kIsDone, true}}))
      .OnAction(
          icon::ActionInstanceId(1),
          icon::ActionWill().ReportStateVariables({{icon::kIsDone, true}}));

  ASSERT_OK_AND_ASSIGN(std::unique_ptr<ExecuteGeometricTrajectory> skill,
                       MakeSkillWithFakeIcon(initial_joints_, {session_will}));
  ExecuteGeometricTrajectoryParams params =
      MakeParams({initial_joints_, OffsetJoint0(0.4)});
  auto* cond = params.mutable_execution_parameters()
                   ->mutable_move_until_signal_condition()
                   ->mutable_comparison();
  cond->set_state_variable_name(
      icon::TrajectoryTrackingActionInfo::kTrajectoryProgress);
  cond->set_operation(Comparison::GREATER_THAN_OR_EQUAL);
  cond->set_double_value(0.5);

  auto request = skill_test_factory_->MakeExecuteRequest(params);
  auto context = MakeExecuteContext();

  ASSERT_OK_AND_ASSIGN(const ExecuteGeometricTrajectoryReturnValue result,
                       ExecuteSkill<ExecuteGeometricTrajectoryReturnValue>(
                           *skill, request, *context));
  EXPECT_TRUE(result.stopped_on_signal());
  EXPECT_NEAR(SyncedJoint0(), stop_pose[0], 1e-6);
}

// Settling timeout maps to structured status code 10701 while preserving
// kDeadlineExceeded and syncing Object World.
TEST_F(ExecuteGeometricTrajectoryTest, ExecuteSettlingTimeoutReturns10701) {
  const std::vector<double> final_pose = OffsetJoint0(0.28);

  icon::SessionWill session_will;
  session_will
      .OnAction(icon::ActionInstanceId(0),
                icon::ActionWill()
                    .SetRobotStatus(MakeRobotStatus(final_pose))
                    .ReportStateVariables({{icon::TrajectoryTrackingActionInfo::
                                                kTrajectoryDoneForSeconds,
                                            5.0}}))
      .OnAction(
          icon::ActionInstanceId(1),
          icon::ActionWill().ReportStateVariables({{icon::kIsDone, true}}));

  ASSERT_OK_AND_ASSIGN(std::unique_ptr<ExecuteGeometricTrajectory> skill,
                       MakeSkillWithFakeIcon(initial_joints_, {session_will}));
  const ExecuteGeometricTrajectoryParams params =
      MakeParams({initial_joints_, OffsetJoint0(0.3)});
  auto request = skill_test_factory_->MakeExecuteRequest(params);
  auto context = MakeExecuteContext();

  absl::Status status = ExecuteSkill(*skill, request, *context);
  EXPECT_THAT(status, StatusIs(absl::StatusCode::kDeadlineExceeded));
  EXPECT_THAT(ExtendedCode(status), Optional(kIconExecutionErrorCode));
  EXPECT_NEAR(SyncedJoint0(), final_pose[0], 1e-6);
}

// GetFootprint reserves WRITE access on arm_part and rejects missing arm_part.
TEST_F(ExecuteGeometricTrajectoryTest, GetFootprintReservesWriteOnArmPart) {
  ASSERT_OK_AND_ASSIGN(
      std::unique_ptr<ExecuteGeometricTrajectory> skill,
      MakeSkillWithFakeIcon(initial_joints_, /*session_behaviors=*/{}));
  auto context = skill_test_factory_->MakeGetFootprintContext({
      .world_id = kTestWorldId,
      .object_world_service = object_world_stub_,
  });

  const ExecuteGeometricTrajectoryParams params =
      MakeParams({initial_joints_, OffsetJoint0(0.2)});
  ASSERT_OK_AND_ASSIGN(
      const Footprint footprint,
      skill->GetFootprint(skill_test_factory_->MakeGetFootprintRequest(params),
                          *context));
  EXPECT_FALSE(footprint.lock_the_universe());
  ASSERT_EQ(footprint.object_reservation_size(), 1);
  EXPECT_EQ(footprint.object_reservation(0).type(),
            ObjectWorldReservation::WRITE);

  const ExecuteGeometricTrajectoryParams missing_arm;
  EXPECT_THAT(
      skill->GetFootprint(
          skill_test_factory_->MakeGetFootprintRequest(missing_arm), *context),
      StatusIs(absl::StatusCode::kInvalidArgument));
}

// Preview records timed world updates without mutating Object World and
// rejects start position drift with 10101.
TEST_F(ExecuteGeometricTrajectoryTest,
       PreviewRecordsTimedUpdatesAndChecksDrift10101) {
  ASSERT_OK_AND_ASSIGN(
      std::unique_ptr<ExecuteGeometricTrajectory> skill,
      MakeSkillWithFakeIcon(initial_joints_, /*session_behaviors=*/{}));

  // Valid path animates via RecordWorldUpdate.
  std::unique_ptr<RecordingPreviewContext> preview_ctx =
      MakeRecordingPreviewContext();
  const ExecuteGeometricTrajectoryParams params =
      MakeParams({initial_joints_, OffsetJoint0(0.3)});
  ASSERT_OK_AND_ASSIGN(
      const ExecuteGeometricTrajectoryReturnValue result,
      PreviewSkill<ExecuteGeometricTrajectoryReturnValue>(
          *skill, skill_test_factory_->MakePreviewRequest(params),
          *preview_ctx));
  EXPECT_FALSE(result.stopped_on_signal());
  EXPECT_GT(result.trajectory_duration_sec(), 0.0);
  EXPECT_GE(preview_ctx->recorded_updates().size(), 2);

  absl::Duration total_elapsed = absl::ZeroDuration();
  for (const auto& rec : preview_ctx->recorded_updates()) {
    EXPECT_TRUE(rec.update.has_update_object_joints());
    EXPECT_GE(rec.elapsed, absl::ZeroDuration());
    total_elapsed += rec.elapsed;
  }
  EXPECT_NEAR(absl::ToDoubleSeconds(total_elapsed),
              result.trajectory_duration_sec(), 1e-6);

  // Drifted start waypoint returns structured error 10101 in Preview.
  std::unique_ptr<RecordingPreviewContext> drift_ctx =
      MakeRecordingPreviewContext();
  const ExecuteGeometricTrajectoryParams drifted =
      MakeParams({OffsetJoint0(0.35), OffsetJoint0(0.5)});
  absl::Status drift_status = PreviewSkill(
      *skill, skill_test_factory_->MakePreviewRequest(drifted), *drift_ctx);
  EXPECT_THAT(drift_status, StatusIs(absl::StatusCode::kFailedPrecondition));
  EXPECT_THAT(ExtendedCode(drift_status),
              Optional(kStartPositionDriftErrorCode));
}

// With `enable_collision_validation` unset, collision validation runs only
// when `blending_radius_rad > 0`.
TEST_F(ExecuteGeometricTrajectoryTest,
       CollisionValidationDefaultsOnWhenBlendingIsPositive) {
  ASSERT_OK_AND_ASSIGN(
      std::unique_ptr<ExecuteGeometricTrajectory> skill,
      MakeSkillWithFakeIcon(initial_joints_, /*session_behaviors=*/{}));
  ExecuteGeometricTrajectoryParams params =
      MakeParams({initial_joints_, CollidingPose(initial_joints_)});
  ASSERT_FALSE(params.has_enable_collision_validation());

  // Zero blending skips collision validation, so the colliding path previews.
  std::unique_ptr<RecordingPreviewContext> unchecked_ctx =
      MakeRecordingPreviewContext();
  EXPECT_THAT(
      PreviewSkill(*skill, skill_test_factory_->MakePreviewRequest(params),
                   *unchecked_ctx),
      IsOk());

  // Positive blending turns collision validation on by default.
  params.set_blending_radius_rad(0.05);
  std::unique_ptr<RecordingPreviewContext> checked_ctx =
      MakeRecordingPreviewContext();
  absl::Status checked_status = PreviewSkill(
      *skill, skill_test_factory_->MakePreviewRequest(params), *checked_ctx);
  EXPECT_THAT(checked_status, StatusIs(absl::StatusCode::kFailedPrecondition));
  EXPECT_THAT(ExtendedCode(checked_status),
              Optional(kCollisionValidationErrorCode));
}

// Negative and NaN blending radii are rejected with 10501.
TEST_F(ExecuteGeometricTrajectoryTest, RejectsNegativeAndNanBlendingRadius) {
  ASSERT_OK_AND_ASSIGN(
      std::unique_ptr<ExecuteGeometricTrajectory> skill,
      MakeSkillWithFakeIcon(initial_joints_, /*session_behaviors=*/{}));
  for (const double blending_radius_rad :
       {-0.1, std::numeric_limits<double>::quiet_NaN()}) {
    SCOPED_TRACE(blending_radius_rad);
    ExecuteGeometricTrajectoryParams params =
        MakeParams({initial_joints_, OffsetJoint0(0.2)});
    params.set_blending_radius_rad(blending_radius_rad);
    params.set_enable_collision_validation(false);
    std::unique_ptr<RecordingPreviewContext> preview_ctx =
        MakeRecordingPreviewContext();
    absl::Status status = PreviewSkill(
        *skill, skill_test_factory_->MakePreviewRequest(params), *preview_ctx);
    EXPECT_THAT(status, StatusIs(absl::StatusCode::kInvalidArgument));
    EXPECT_THAT(ExtendedCode(status), Optional(kJointLimitErrorCode));
  }
}

}  // namespace
}  // namespace intrinsic::skills
