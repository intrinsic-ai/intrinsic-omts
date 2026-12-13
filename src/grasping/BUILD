load("@intrinsic-core//bazel:python.bzl", "py_library")

package(default_visibility = ["//visibility:public"])

py_library(
    name = "candidates",
    srcs = [
        "__init__.py",
        "candidates.py",
        "clearance.py",
        "contacts.py",
        "mesh.py",
        "params.py",
    ],
    deps = ["@ai_intrinsic_sdks_pip_deps//numpy"],
)
