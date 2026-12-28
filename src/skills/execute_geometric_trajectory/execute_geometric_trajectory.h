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

#ifndef SRC_SKILLS_EXECUTE_GEOMETRIC_TRAJECTORY_EXECUTE_GEOMETRIC_TRAJECTORY_H_
#define SRC_SKILLS_EXECUTE_GEOMETRIC_TRAJECTORY_EXECUTE_GEOMETRIC_TRAJECTORY_H_

#include <functional>
#include <memory>

#include "absl/status/statusor.h"
#include "absl/time/time.h"
#include "google/protobuf/message.h"
#include "intrinsic/assets/proto/v1/resolved_dependency.pb.h"
#include "intrinsic/icon/equipment/resolved_dependency_utils.h"
#include "intrinsic/skills/cc/skill_interface.h"
#include "intrinsic/skills/proto/footprint.pb.h"

namespace intrinsic::skills {

// Executes a pre-planned geometric joint path on a single-robot ICON cell.
//
// Time-parameterizes waypoints via B-spline blending and TOPP-RA against ICON
// application limits, optionally checks post-smoothing collisions against
// Object World, streams execution through `intrinsic.trajectory_tracking`, and
// syncs final sensed joints to Object World on any exit.
class ExecuteGeometricTrajectory : public SkillInterface {
 public:
  // Injectable connector callback so unit tests can bind an in-process ICON
  // server without opening TCP sockets.
  using IconConnector =
      std::function<absl::StatusOr<icon::IconResolvedDependency>(
          const intrinsic_proto::assets::v1::ResolvedDependency&,
          absl::Duration)>;

  static std::unique_ptr<SkillInterface> CreateSkill();

  // Test-oriented constructor with custom ICON connection factory.
  explicit ExecuteGeometricTrajectory(IconConnector icon_connector);

  absl::StatusOr<intrinsic_proto::skills::Footprint> GetFootprint(
      const GetFootprintRequest& request,
      GetFootprintContext& context) const override;

  absl::StatusOr<std::unique_ptr<google::protobuf::Message>> Preview(
      const PreviewRequest& request, PreviewContext& context) override;

  absl::StatusOr<std::unique_ptr<google::protobuf::Message>> Execute(
      const ExecuteRequest& request, ExecuteContext& context) override;

 private:
  IconConnector icon_connector_;
};

}  // namespace intrinsic::skills

#endif  // SRC_SKILLS_EXECUTE_GEOMETRIC_TRAJECTORY_EXECUTE_GEOMETRIC_TRAJECTORY_H_
