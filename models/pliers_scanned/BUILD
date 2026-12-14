load("@intrinsic-core//intrinsic_sdk/intrinsic/assets/scene_objects/build_defs:scene_object.bzl", "intrinsic_scene_object")
load("@intrinsic-core//intrinsic_sdk/intrinsic/scene/build_defs:sdf_scene_object.bzl", "sdf_scene_object")

package(default_visibility = ["//visibility:public"])

filegroup(
    name = "pliers_scanned_filegroup",
    srcs = ["pliers_scanned.glb"],
)

sdf_scene_object(
    name = "pliers_scanned_scene_object",
    src = "pliers_scanned.sdf",
    sdf_assets = [":pliers_scanned_filegroup"],
)

intrinsic_scene_object(
    name = "pliers_scanned",
    manifest = ":pliers_scanned_manifest.textproto",
    scene_object = ":pliers_scanned_scene_object",
)
