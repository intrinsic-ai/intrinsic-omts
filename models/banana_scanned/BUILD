load("@intrinsic-core//intrinsic_sdk/intrinsic/assets/scene_objects/build_defs:scene_object.bzl", "intrinsic_scene_object")
load("@intrinsic-core//intrinsic_sdk/intrinsic/scene/build_defs:sdf_scene_object.bzl", "sdf_scene_object")

package(default_visibility = ["//visibility:public"])

filegroup(
    name = "banana_scanned_filegroup",
    srcs = ["banana_scanned.glb"],
)

sdf_scene_object(
    name = "banana_scanned_scene_object",
    src = "banana_scanned.sdf",
    sdf_assets = [":banana_scanned_filegroup"],
)

intrinsic_scene_object(
    name = "banana_scanned",
    manifest = ":banana_scanned_manifest.textproto",
    scene_object = ":banana_scanned_scene_object",
)
