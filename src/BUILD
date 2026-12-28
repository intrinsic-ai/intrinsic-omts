load("@intrinsic-core//bazel:python.bzl", "py_binary", "py_library")

package(default_visibility = ["//visibility:public"])

py_binary(
    name = "omts_app",
    srcs = ["main.py"],
    data = ["//configs:all_configs"],
    main = "main.py",
    deps = [
        "//src/behaviors",
        "//src/core",
        "//src/hardware",
        "//src/hardware:grasp_planners",
        "//src/hardware:motion_backend_factory",
        "//src/utils",
        "@com_google_absl_py//absl:app",
        "@com_google_absl_py//absl/flags",
        "@com_google_absl_py//absl/logging",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:deployments",
    ],
)

py_library(
    name = "motion_planning_test_app_lib",
    srcs = ["motion_planning_test_app.py"],
    deps = [
        "//src/behaviors:motion_planning_test_bt",
        "//src/core:config",
        "//src/core:types",
        "//src/hardware:motion_backend_factory",
        "//src/hardware:robot",
        "//src/utils:execution_utils",
        "@com_google_absl_py//absl:app",
        "@com_google_absl_py//absl/flags",
        "@com_google_absl_py//absl/logging",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:deployments",
    ],
)

py_binary(
    name = "motion_planning_test_app",
    srcs = ["motion_planning_test_app.py"],
    data = ["//configs:all_configs"],
    main = "motion_planning_test_app.py",
    deps = [
        ":motion_planning_test_app_lib",
    ],
)
