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

load("@rules_cc//cc:defs.bzl", "cc_library", "cc_test")

package(default_visibility = ["//visibility:public"])

cc_library(
    name = "geometric_trajectory_parameterizer",
    srcs = ["geometric_trajectory_parameterizer.cc"],
    hdrs = ["geometric_trajectory_parameterizer.h"],
    deps = [
        "@abseil-cpp//absl/log",
        "@abseil-cpp//absl/status",
        "@abseil-cpp//absl/status:statusor",
        "@abseil-cpp//absl/strings",
        "@abseil-cpp//absl/strings:str_format",
        "@abseil-cpp//absl/time",
        "@abseil-cpp//absl/types:span",
        "@intrinsic-core//intrinsic/world",
        "@intrinsic-core//intrinsic/world/collision:collision_context_cc_proto",
        "@intrinsic-core//intrinsic/world/conversion:world_from_object_proto",
        "@intrinsic-core//intrinsic/world/util:download_world_util",
        "@intrinsic-core//intrinsic_control/intrinsic/icon/proto:joint_trajectory_conversion",
        "@intrinsic-core//intrinsic_kinematics/intrinsic/kinematics/types:cartesian_limits",
        "@intrinsic-core//intrinsic_kinematics/intrinsic/kinematics/types:joint_limits",
        "@intrinsic-core//intrinsic_kinematics/intrinsic/kinematics/types:joint_trajectories",
        "@intrinsic-core//intrinsic_motion_planning/intrinsic/motion_planning/path_planning:path_segment",
        "@intrinsic-core//intrinsic_motion_planning/intrinsic/motion_planning/trajectory_planning:trajectory_utils",
        "@intrinsic-core//intrinsic_motion_planning/intrinsic/motion_planning/trajectory_planning:validation",
        "@intrinsic-core//intrinsic_motion_planning/intrinsic/motion_planning/trajectory_planning/path_refinement:path_refinement_utils",
        "@intrinsic-core//intrinsic_motion_planning/intrinsic/motion_planning/trajectory_planning/topp:path_and_trajectory",
        "@intrinsic-core//intrinsic_motion_planning/intrinsic/motion_planning/trajectory_planning/topp:refine_path_and_compute_acceleration_limited_trajectory",
        "@intrinsic-core//intrinsic_motion_planning/intrinsic/motion_planning/trajectory_planning/topp:topp_options",
        "@intrinsic-core//intrinsic_sdk/intrinsic/eigenmath",
        "@intrinsic-core//intrinsic_sdk/intrinsic/util/status:get_extended_status",
        "@intrinsic-core//intrinsic_sdk/intrinsic/util/status:status_builder",
        "@intrinsic-core//intrinsic_sdk/intrinsic/util/status:status_macros",
        "@intrinsic-core//intrinsic_sdk/intrinsic/world:entity_id",
        "@intrinsic-core//intrinsic_sdk/intrinsic/world:geometry_types",
        "@intrinsic-core//intrinsic_sdk/intrinsic/world/objects:kinematic_object",
        "@intrinsic-core//intrinsic_sdk/intrinsic/world/objects:object_world_client",
        "@intrinsic-core//intrinsic_sdk/intrinsic/world/objects:world_object",
        "@intrinsic-core//intrinsic_sdk/intrinsic/world/proto:object_world_service_cc_proto",
        "@intrinsic_apis//intrinsic/icon/proto:joint_space_cc_proto",
        "@intrinsic_apis//intrinsic/motion_planning/proto/v1:motion_planning_cc_proto",
        "@intrinsic_apis//intrinsic/motion_planning/proto/v1:motion_planning_limits_cc_proto",
        "@intrinsic_apis//intrinsic/world/proto:collision_checker_config_cc_proto",
        "@intrinsic_apis//intrinsic/world/proto:collision_settings_cc_proto",
    ],
)

cc_test(
    name = "geometric_trajectory_parameterizer_test",
    srcs = ["geometric_trajectory_parameterizer_test.cc"],
    data = [
        "@intrinsic-core//intrinsic_runtime/intrinsic/world/test_data:4_robots_cube_object_world",
    ],
    deps = [
        ":geometric_trajectory_parameterizer",
        "@abseil-cpp//absl/status",
        "@abseil-cpp//absl/status:status_matchers",
        "@abseil-cpp//absl/status:statusor",
        "@com_google_googletest//:gtest_main",
        "@intrinsic-core//intrinsic_kinematics/intrinsic/kinematics/types:joint_limits",
        "@intrinsic-core//intrinsic_motion_planning/intrinsic/motion_planning/trajectory_planning/path_refinement:path_refinement_utils",
        "@intrinsic-core//intrinsic_runtime/intrinsic/world/service/test:world_service_fake",
        "@intrinsic-core//intrinsic_sdk/intrinsic/eigenmath",
        "@intrinsic-core//intrinsic_sdk/intrinsic/util/path_resolver",
        "@intrinsic-core//intrinsic_sdk/intrinsic/util/status:get_extended_status",
        "@intrinsic-core//intrinsic_sdk/intrinsic/world/objects:kinematic_object",
        "@intrinsic-core//intrinsic_sdk/intrinsic/world/objects:object_world_client",
        "@intrinsic-core//intrinsic_sdk/intrinsic/world/proto:object_world_service_cc_grpc_proto",
        "@intrinsic_apis//intrinsic/icon/proto:joint_space_cc_proto",
        "@intrinsic_apis//intrinsic/kinematics/types:dynamic_limits_check_mode_cc_proto",
        "@intrinsic_apis//intrinsic/motion_planning/proto/v1:motion_planning_cc_proto",
        "@intrinsic_apis//intrinsic/motion_planning/proto/v1:motion_planning_limits_cc_proto",
        "@intrinsic_apis//intrinsic/world/proto:collision_settings_cc_proto",
    ],
)
