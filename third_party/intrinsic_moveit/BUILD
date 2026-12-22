load("@intrinsic-core//bazel:python.bzl", "py_library")

# Deliberately NOT //visibility:public. Only //src/hardware:grasp_planners and
# //src/hardware:motion_backends, the factories that construct the configured
# grasp and motion backends, may depend on this integration; nothing else in
# src/ or tools/ may. See README.md in this directory.
package(default_visibility = ["//third_party/intrinsic_moveit:__subpackages__"])

py_library(
    name = "moveit_grasp_planner",
    srcs = ["moveit_grasp_planner.py"],
    visibility = [
        "//src/hardware:__pkg__",
        "//third_party/intrinsic_moveit:__subpackages__",
    ],
    deps = [
        "//src/hardware:grasping",
        "//src/utils:script_utils",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:behavior_tree",
        "@intrinsic_apis//intrinsic/world/proto:object_world_refs_py_pb2",
    ],
)

py_library(
    name = "moveit_grasp_planning",
    srcs = ["moveit_grasp_planning.py"],
    deps = [
        ":moveit_grasp_planner",
        "//src/behaviors:motions",
        "//src/hardware:robot",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:behavior_tree",
    ],
)

py_library(
    name = "moveit_motion_backend",
    srcs = ["moveit_motion_backend.py"],
    visibility = [
        "//src/hardware:__pkg__",
        "//third_party/intrinsic_moveit:__subpackages__",
    ],
    deps = [
        "//src/core:config",
        "//src/core:types",
        "//src/hardware:motion_backend",
        "//src/utils:math_utils",
        "//src/utils:script_utils",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:behavior_tree",
        "@intrinsic_apis//intrinsic/math/proto:point_py_pb2",
        "@intrinsic_apis//intrinsic/math/proto:pose_py_pb2",
        "@intrinsic_apis//intrinsic/math/proto:quaternion_py_pb2",
        "@intrinsic_apis//intrinsic/world/proto:collision_settings_py_pb2",
        "@intrinsic_apis//intrinsic/world/proto:object_world_refs_py_pb2",
    ],
)
