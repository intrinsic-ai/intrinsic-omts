load("@intrinsic-core//bazel:python.bzl", "py_test")

package(default_visibility = ["//third_party/intrinsic_moveit:__subpackages__"])

py_test(
    name = "test_moveit_grasp_planning",
    srcs = ["test_moveit_grasp_planning.py"],
    deps = [
        "//src/hardware:grasping",
        "//src/hardware:robot",
        "//third_party/intrinsic_moveit:moveit_grasp_planner",
        "//third_party/intrinsic_moveit:moveit_grasp_planning",
        "//third_party/intrinsic_moveit/tools:moveit_plan_grasp_and_move_lib",
        "@com_google_absl_py//absl/testing:absltest",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:behavior_tree",
    ],
)

py_test(
    name = "test_moveit_motion_backend",
    srcs = ["test_moveit_motion_backend.py"],
    deps = [
        "//src/core:config",
        "//src/core:types",
        "//src/hardware:motion_backend",
        "//src/hardware:robot",
        "//third_party/intrinsic_moveit:moveit_motion_backend",
        "@com_google_absl_py//absl/testing:absltest",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:behavior_tree",
        "@intrinsic-core//intrinsic_sdk/intrinsic/world/proto:object_world_service_py_pb2",
        "@intrinsic-core//intrinsic_sdk/intrinsic/world/python:object_world_resources",
        "@intrinsic_apis//intrinsic/icon/proto:joint_space_py_pb2",
    ],
)
