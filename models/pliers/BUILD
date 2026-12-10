load("@intrinsic-core//intrinsic_sdk/intrinsic/assets/scene_objects/build_defs:scene_object.bzl", "intrinsic_scene_object")
load("@intrinsic-core//intrinsic_sdk/intrinsic/scene/build_defs:sdf_scene_object.bzl", "sdf_scene_object")

package(default_visibility = ["//visibility:public"])

filegroup(
    name = "pliers_filegroup",
    srcs = ["pliers.glb"],
)

sdf_scene_object(
    name = "pliers_scene_object",
    src = "pliers.sdf",
    sdf_assets = [":pliers_filegroup"],
)

intrinsic_scene_object(
    name = "pliers",
    manifest = ":pliers_manifest.textproto",
    scene_object = ":pliers_scene_object",
)
