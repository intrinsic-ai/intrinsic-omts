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

load("@com_google_protobuf//bazel:cc_proto_library.bzl", "cc_proto_library")
load("@com_google_protobuf//bazel:proto_library.bzl", "proto_library")
load("@com_google_protobuf//bazel:py_proto_library.bzl", "py_proto_library")
load("@intrinsic-core//bazel:container.bzl", "container_image")
load(
    "@intrinsic-core//intrinsic_sdk/intrinsic/skills/build_defs:skill.bzl",
    "cc_skill",
    "skill_manifest",
)
load("@rules_cc//cc:defs.bzl", "cc_library", "cc_test")

package(default_visibility = ["//visibility:public"])

proto_library(
    name = "execute_geometric_trajectory_proto",
    srcs = ["execute_geometric_trajectory.proto"],
    deps = [
        "@intrinsic_apis//intrinsic/assets/proto:field_metadata_proto",
        "@intrinsic_apis//intrinsic/assets/proto/v1:resolved_dependency_proto",
        "@intrinsic_apis//intrinsic/icon/proto/v1:condition_types_proto",
        "@intrinsic_apis//intrinsic/motion_planning/proto/v1:motion_planning_limits_proto",
        "@intrinsic_apis//intrinsic/motion_planning/proto/v1:motion_planning_proto",
        "@intrinsic_apis//intrinsic/world/proto:collision_settings_proto",
        "@intrinsic_apis//intrinsic/world/proto:object_world_refs_proto",
    ],
)

cc_proto_library(
    name = "execute_geometric_trajectory_cc_proto",
    deps = [":execute_geometric_trajectory_proto"],
)

py_proto_library(
    name = "execute_geometric_trajectory_py_pb2",
    deps = [":execute_geometric_trajectory_proto"],
)

skill_manifest(
    name = "execute_geometric_trajectory_manifest",
    src = "execute_geometric_trajectory_manifest.textproto",
    deps = [":execute_geometric_trajectory_proto"],
)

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

cc_library(
    name = "execute_geometric_trajectory",
    srcs = ["execute_geometric_trajectory.cc"],
    hdrs = ["execute_geometric_trajectory.h"],
    deps = [
        ":execute_geometric_trajectory_cc_proto",
        ":geometric_trajectory_parameterizer",
        "@abseil-cpp//absl/cleanup",
        "@abseil-cpp//absl/log",
        "@abseil-cpp//absl/status",
        "@abseil-cpp//absl/status:statusor",
        "@abseil-cpp//absl/strings",
        "@abseil-cpp//absl/strings:str_format",
        "@abseil-cpp//absl/time",
        "@com_google_protobuf//:protobuf",
        "@intrinsic-core//intrinsic/logging:log_item_builder",
        "@intrinsic-core//intrinsic_control/intrinsic/icon/cc_client:client",
        "@intrinsic-core//intrinsic_control/intrinsic/icon/cc_client:robot_config",
        "@intrinsic-core//intrinsic_control/intrinsic/icon/equipment:resolved_dependency_utils",
        "@intrinsic-core//intrinsic_control/intrinsic/icon/utils:arm_utils",
        "@intrinsic-core//intrinsic_kinematics/intrinsic/kinematics/types:joint_limits",
        "@intrinsic-core//intrinsic_kinematics/intrinsic/kinematics/types:joint_limits_xd",
        "@intrinsic-core//intrinsic_motion_planning/intrinsic/motion_planning:trajectory_execution_utils",
        "@intrinsic-core//intrinsic_sdk/intrinsic/connect/cc/grpc:channel",
        "@intrinsic-core//intrinsic_sdk/intrinsic/eigenmath",
        "@intrinsic-core//intrinsic_sdk/intrinsic/logging:data_logger_client",
        "@intrinsic-core//intrinsic_sdk/intrinsic/skills/cc:skill_interface",
        "@intrinsic-core//intrinsic_sdk/intrinsic/skills/cc:skill_utils",
        "@intrinsic-core//intrinsic_sdk/intrinsic/util:proto_time",
        "@intrinsic-core//intrinsic_sdk/intrinsic/util/status:status_macros",
        "@intrinsic-core//intrinsic_sdk/intrinsic/world/objects:kinematic_object",
        "@intrinsic-core//intrinsic_sdk/intrinsic/world/objects:object_world_client",
        "@intrinsic_apis//intrinsic/assets/proto/v1:resolved_dependency_cc_proto",
        "@intrinsic_apis//intrinsic/icon/proto:generic_part_config_cc_proto",
        "@intrinsic_apis//intrinsic/icon/proto:joint_space_cc_proto",
        "@intrinsic_apis//intrinsic/icon/proto:part_status_cc_proto",
        "@intrinsic_apis//intrinsic/icon/proto/v1:condition_types_cc_proto",
        "@intrinsic_apis//intrinsic/skills/proto:footprint_cc_proto",
        "@intrinsic_apis//intrinsic/world/proto:object_world_updates_cc_proto",
    ],
)

# Mirrors @intrinsic-core//intrinsic/kubernetes:base-image-oci, which is private
# outside @intrinsic-core.
container_image(
    name = "cc_base_image",
    base = "@distroless_base",
    entrypoint = [
        "/dumb-init",
        "--",
    ],
    files = ["@dumb-init"],
)

cc_skill(
    name = "execute_geometric_trajectory_skill",
    base_image = ":cc_base_image",
    manifest = ":execute_geometric_trajectory_manifest",
    deps = [
        ":execute_geometric_trajectory",
        ":execute_geometric_trajectory_cc_proto",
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

cc_test(
    name = "execute_geometric_trajectory_test",
    srcs = ["execute_geometric_trajectory_test.cc"],
    data = [
        "@intrinsic-core//intrinsic_runtime/intrinsic/world/test_data:4_robots_cube_object_world",
    ],
    deps = [
        ":execute_geometric_trajectory",
        ":execute_geometric_trajectory_cc_proto",
        ":geometric_trajectory_parameterizer",
        "@abseil-cpp//absl/status",
        "@abseil-cpp//absl/status:status_matchers",
        "@abseil-cpp//absl/status:statusor",
        "@abseil-cpp//absl/strings",
        "@abseil-cpp//absl/synchronization",
        "@abseil-cpp//absl/time",
        "@abseil-cpp//absl/types:span",
        "@com_github_grpc_grpc//:grpc++",
        "@com_google_googletest//:gtest_main",
        "@intrinsic-core//intrinsic_control/intrinsic/icon/actions:trajectory_tracking_action_info",
        "@intrinsic-core//intrinsic_control/intrinsic/icon/cc_client/testing:rtcl_controller_fake_robot_connection",
        "@intrinsic-core//intrinsic_control/intrinsic/icon/cc_client/testing:rtcl_controller_fake_session",
        "@intrinsic-core//intrinsic_control/intrinsic/icon/common:builtins",
        "@intrinsic-core//intrinsic_control/intrinsic/icon/common:id_types",
        "@intrinsic-core//intrinsic_control/intrinsic/icon/equipment:resolved_dependency_utils",
        # Keeps alwayslink default RTCL action registrations linked into the test binary.
        "@intrinsic-core//intrinsic_control/intrinsic/icon/equipment/testing:fake_channel_factory",
        "@intrinsic-core//intrinsic_control/intrinsic/icon/server/testing:in_process_server",
        "@intrinsic-core//intrinsic_kinematics/intrinsic/kinematics/types:joint_limits",
        "@intrinsic-core//intrinsic_kinematics/intrinsic/kinematics/types:joint_limits_xd",
        "@intrinsic-core//intrinsic_runtime/intrinsic/world/service/test:world_service_fake",
        "@intrinsic-core//intrinsic_sdk/intrinsic/eigenmath",
        "@intrinsic-core//intrinsic_sdk/intrinsic/skills/cc:skill_canceller",
        "@intrinsic-core//intrinsic_sdk/intrinsic/skills/cc:skill_interface",
        "@intrinsic-core//intrinsic_sdk/intrinsic/skills/testing:skill_test_utils_cc",
        "@intrinsic-core//intrinsic_sdk/intrinsic/util/grpc:channel_interface",
        "@intrinsic-core//intrinsic_sdk/intrinsic/util/path_resolver",
        "@intrinsic-core//intrinsic_sdk/intrinsic/util/status:get_extended_status",
        "@intrinsic-core//intrinsic_sdk/intrinsic/util/status:status_macros",
        "@intrinsic-core//intrinsic_sdk/intrinsic/util/thread",
        "@intrinsic-core//intrinsic_sdk/intrinsic/world/objects:kinematic_object",
        "@intrinsic-core//intrinsic_sdk/intrinsic/world/objects:object_world_client",
        "@intrinsic-core//intrinsic_sdk/intrinsic/world/proto:object_world_service_cc_grpc_proto",
        "@intrinsic_apis//intrinsic/icon/proto:joint_space_cc_proto",
        "@intrinsic_apis//intrinsic/icon/proto:part_status_cc_proto",
        "@intrinsic_apis//intrinsic/icon/proto/v1:condition_types_cc_proto",
        "@intrinsic_apis//intrinsic/icon/proto/v1:service_cc_proto",
        "@intrinsic_apis//intrinsic/icon/proto/v1:types_cc_proto",
        "@intrinsic_apis//intrinsic/kinematics/types:dynamic_limits_check_mode_cc_proto",
        "@intrinsic_apis//intrinsic/motion_planning/proto/v1:motion_planning_cc_proto",
        "@intrinsic_apis//intrinsic/skills/proto:footprint_cc_proto",
        "@intrinsic_apis//intrinsic/world/proto:collision_settings_cc_proto",
        "@intrinsic_apis//intrinsic/world/proto:object_world_refs_cc_proto",
        "@intrinsic_apis//intrinsic/world/proto:object_world_updates_cc_proto",
    ],
)
