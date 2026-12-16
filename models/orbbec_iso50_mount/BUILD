load("@intrinsic-core//intrinsic_sdk/intrinsic/assets/scene_objects/build_defs:scene_object.bzl", "intrinsic_scene_object")
load("@intrinsic-core//intrinsic_sdk/intrinsic/scene/build_defs:sdf_scene_object.bzl", "sdf_scene_object")

package(default_visibility = ["//visibility:public"])

filegroup(
    name = "orbbec_iso50_mount_filegroup",
    srcs = ["orbbec_iso50_mount.glb"],
)

sdf_scene_object(
    name = "orbbec_iso50_mount_scene_object",
    src = "orbbec_iso50_mount.sdf",
    sdf_assets = [":orbbec_iso50_mount_filegroup"],
)

intrinsic_scene_object(
    name = "orbbec_iso50_mount",
    manifest = ":orbbec_iso50_mount_manifest.textproto",
    scene_object = ":orbbec_iso50_mount_scene_object",
)
