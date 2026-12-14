load("@intrinsic-core//bazel:python.bzl", "py_binary", "py_library")

package(default_visibility = ["//visibility:public"])

py_library(
    name = "grasp_tool_lib",
    srcs = ["grasp_tool_lib.py"],
    # load_app_config reads the gripper catalogue from the runfiles.
    data = ["//configs:all_configs"],
    deps = [
        "//src/core:config",
        "//src/grasping:candidates",
        "//src/grasping:params",
        "@ai_intrinsic_sdks_pip_deps//numpy",
    ],
)

py_library(
    name = "benchmark_grasps_lib",
    srcs = ["benchmark_grasps.py"],
    deps = [
        ":grasp_tool_lib",
        "//src/grasping:candidates",
    ],
)

py_binary(
    name = "benchmark_grasps",
    srcs = ["benchmark_grasps.py"],
    main = "benchmark_grasps.py",
    deps = [
        ":benchmark_grasps_lib",
    ],
)

py_library(
    name = "plot_grasps_lib",
    srcs = ["plot_grasps.py"],
    deps = [
        ":grasp_tool_lib",
        "//src/grasping:candidates",
        "@ai_intrinsic_sdks_pip_deps//matplotlib",
        "@ai_intrinsic_sdks_pip_deps//numpy",
    ],
)

py_binary(
    name = "plot_grasps",
    srcs = ["plot_grasps.py"],
    main = "plot_grasps.py",
    deps = [
        ":plot_grasps_lib",
    ],
)
