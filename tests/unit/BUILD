load("@com_google_protobuf//bazel:py_proto_library.bzl", "py_proto_library")
load("@intrinsic-core//bazel:python.bzl", "py_test")
load("//bazel:solution_manifest.bzl", "solution_manifest_only")

package(default_visibility = ["//visibility:public"])

solution_manifest_only(
    name = "pinch_gripper_service_asset_info",
    skills = [
        "@intrinsic-core//intrinsic_hardware/intrinsic/hardware/gripper/service_asset:pinch_gripper_realtime_control_service",
    ],
)

# buildifier: disable=LANG_proto_library-colocation
py_proto_library(
    name = "hal_adio_part_config_py_pb2",
    deps = ["@intrinsic_apis//intrinsic/icon/control/parts/hal/adio_part:hal_adio_part_config_proto"],
)

# buildifier: disable=LANG_proto_library-colocation
py_proto_library(
    name = "hal_arm_part_config_py_pb2",
    deps = ["@intrinsic_apis//intrinsic/icon/control/parts/hal/arm_part:hal_arm_part_config_proto"],
)

# buildifier: disable=LANG_proto_library-colocation
py_proto_library(
    name = "hal_force_torque_sensor_part_config_py_pb2",
    deps = ["@intrinsic_apis//intrinsic/icon/control/parts/hal/force_torque_sensor_part:hal_force_torque_sensor_part_config_proto"],
)

# buildifier: disable=LANG_proto_library-colocation
py_proto_library(
    name = "hardware_module_config_py_pb2",
    deps = ["@intrinsic_apis//intrinsic/icon/hal/proto:hardware_module_config_proto"],
)

# buildifier: disable=LANG_proto_library-colocation
py_proto_library(
    name = "ur_module_config_py_pb2",
    deps = ["@intrinsic-core//intrinsic_control/intrinsic/icon/hardware_modules/universal_robots:config_proto"],
)

py_test(
    name = "test_grasp_candidates",
    srcs = ["test_grasp_candidates.py"],
    deps = [
        "//src/grasping:candidates",
        "//src/grasping:params",
        "@ai_intrinsic_sdks_pip_deps//numpy",
        "@com_google_absl_py//absl/testing:absltest",
    ],
)

py_test(
    name = "test_antipodal_mesh_plan_grasp",
    srcs = ["test_antipodal_mesh_plan_grasp.py"],
    deps = [
        "//src/core:config",
        "//src/grasping:params",
        "//src/hardware:antipodal_mesh_grasp_planner",
        "//src/skills/antipodal_mesh_plan_grasp",
        "//src/skills/antipodal_mesh_plan_grasp:antipodal_mesh_plan_grasp_py_pb2",
        "@ai_intrinsic_sdks_pip_deps//numpy",
        "@com_github_grpc_grpc//src/python/grpcio/grpc:grpcio",
        "@com_google_absl_py//absl/testing:absltest",
        "@com_google_protobuf//:protobuf_python",
        "@intrinsic-core//intrinsic_sdk/intrinsic/math/python:data_types",
        "@intrinsic-core//intrinsic_sdk/intrinsic/skills/python:skill_interface",
        "@intrinsic-core//intrinsic_sdk/intrinsic/world/proto:object_world_service_py_pb2",
        "@intrinsic_apis//intrinsic/geometry/proto/v1:inline_geometry_py_pb2",
    ],
)

py_test(
    name = "test_mesh_workpieces",
    srcs = ["test_mesh_workpieces.py"],
    data = [
        "//configs:all_configs",
        "//models/banana:banana_filegroup",
        "//models/banana_scanned:banana_scanned_filegroup",
        "//models/bracket:bracket_filegroup",
        "//models/pliers_scanned:pliers_scanned_filegroup",
        "//models/raw_stock_2x3x5:raw_stock_2x3x5_filegroup",
    ],
    deps = [
        "//src/core:config",
        "//src/grasping:candidates",
        "@ai_intrinsic_sdks_pip_deps//numpy",
        "@com_google_absl_py//absl/testing:absltest",
        "@com_google_protobuf//:protobuf_python",
        "@intrinsic-core//intrinsic_sdk/intrinsic/math/python:data_types",
        "@intrinsic_apis//intrinsic/world/proto:object_world_updates_py_pb2",
    ],
)

py_test(
    name = "test_grasp_tools",
    srcs = ["test_grasp_tools.py"],
    data = [
        "//configs:all_configs",
        "//models/banana:banana_filegroup",
    ],
    deps = [
        "//src/core:config",
        "//src/grasping:candidates",
        "//src/grasping:params",
        "//tools/grasping:benchmark_grasps_lib",
        "//tools/grasping:grasp_tool_lib",
        "//tools/grasping:plot_grasps_lib",
        "@ai_intrinsic_sdks_pip_deps//numpy",
        "@ai_intrinsic_sdks_pip_deps//pyyaml",
        "@com_google_absl_py//absl/testing:absltest",
    ],
)

py_test(
    name = "test_tray",
    srcs = ["test_tray.py"],
    deps = [
        "//src/core:tray",
        "//src/core:types",
        "@com_google_absl_py//absl/testing:absltest",
    ],
)

py_test(
    name = "test_workpiece",
    srcs = ["test_workpiece.py"],
    deps = [
        "//src/core:types",
        "//src/core:workcell",
        "//src/core:workpiece",
        "@com_google_absl_py//absl/testing:absltest",
    ],
)

py_test(
    name = "test_infeed",
    srcs = ["test_infeed.py"],
    deps = [
        "//src/core:config",
        "//src/core:infeed",
        "//src/core:tray",
        "//src/core:types",
        "@com_google_absl_py//absl/testing:absltest",
    ],
)

py_test(
    name = "test_hardware_adapters",
    srcs = ["test_hardware_adapters.py"],
    deps = [
        "//src/core:config",
        "//src/core:types",
        "//src/hardware:gripper",
        "//src/hardware:machine",
        "//src/hardware:robot",
        "//src/hardware:vision",
        "@com_google_absl_py//absl/testing:absltest",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:behavior_tree",
    ],
)

py_test(
    name = "test_behaviors",
    srcs = ["test_behaviors.py"],
    data = [
        "//:omts_solution_manifest",
        "//configs:all_configs",
    ],
    deps = [
        "//src/behaviors:machine_tending_bt",
        "//src/core:config",
        "//src/core:infeed",
        "//src/core:types",
        "//src/core:workpiece",
        "//src/hardware:grasping",
        "//src/hardware:gripper",
        "//src/hardware:machine",
        "//src/hardware:robot",
        "//src/hardware:vision",
        "@com_google_absl_py//absl/testing:absltest",
        "@com_google_protobuf//:protobuf_python",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:behavior_tree",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:deployments",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:proto_building",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:provided",
        "@intrinsic-core//intrinsic_sdk/intrinsic/world/proto:object_world_service_py_pb2",
        "@intrinsic-core//intrinsic_sdk/intrinsic/world/python:object_world_resources",
        "@intrinsic_apis//intrinsic/assets/build_defs:asset_py_pb2",
        "@intrinsic_apis//intrinsic/assets/proto:asset_type_py_pb2",
        "@intrinsic_apis//intrinsic/assets/proto:id_py_pb2",
        "@intrinsic_apis//intrinsic/executive/proto:behavior_tree_py_pb2",
        "@intrinsic_apis//intrinsic/executive/proto:proto_builder_py_pb2",
        "@intrinsic_apis//intrinsic/resources/proto:resource_handle_py_pb2",
        "@intrinsic_apis//intrinsic/skills/proto:equipment_py_pb2",
        "@intrinsic_apis//intrinsic/skills/proto:skill_manifest_py_pb2",
    ],
)

py_test(
    name = "test_move_to_frame",
    srcs = ["test_move_to_frame.py"],
    deps = [
        "//src/core:config",
        "//src/hardware:robot",
        "//tools/jogging:move_to_frame_lib",
        "@com_google_absl_py//absl/testing:absltest",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:behavior_tree",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:execution",
    ],
)

py_test(
    name = "test_move_to_joint",
    srcs = ["test_move_to_joint.py"],
    deps = [
        "//src/core:config",
        "//src/core:types",
        "//src/utils:world_utils",
        "//tools/jogging:jog_interactive_lib",
        "//tools/jogging:move_to_joint_lib",
        "//tools/jogging:store_joint_config_lib",
        "@com_google_absl_py//absl/testing:absltest",
    ],
)

alias(
    name = "test_store_joint_config",
    actual = ":test_move_to_joint",
)

py_test(
    name = "test_store_frame",
    srcs = ["test_store_frame.py"],
    deps = [
        "//src/utils:world_utils",
        "//tools/jogging:store_frame_lib",
        "@com_google_absl_py//absl/testing:absltest",
        "@intrinsic-core//intrinsic_sdk/intrinsic/math/python:data_types",
        "@intrinsic_apis//intrinsic/world/proto:object_world_updates_py_pb2",
    ],
)

py_test(
    name = "test_script_utils",
    srcs = ["test_script_utils.py"],
    deps = [
        "//src/utils:dynamic_frame_calculator",
        "//src/utils:script_utils",
        "@com_google_absl_py//absl/testing:absltest",
    ],
)

py_test(
    name = "test_control_gripper",
    srcs = ["test_control_gripper.py"],
    deps = [
        "//src/core:config",
        "//src/hardware:gripper",
        "//tools/gripper:control_gripper_lib",
        "@com_google_absl_py//absl/testing:absltest",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:execution",
    ],
)

py_test(
    name = "test_control_machine",
    srcs = ["test_control_machine.py"],
    deps = [
        "//src/core:config",
        "//src/hardware:machine",
        "//tools/machine:control_machine_lib",
        "@com_google_absl_py//absl/testing:absltest",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:execution",
    ],
)

py_test(
    name = "test_apply_scene_updates",
    srcs = ["test_apply_scene_updates.py"],
    deps = [
        "//src/utils:world_utils",
        "//tools/world:apply_scene_updates_lib",
        "//tools/world:inspect_world_lib",
        "@com_google_absl_py//absl/testing:absltest",
    ],
)

py_test(
    name = "test_edit_frames_rviz",
    srcs = ["test_edit_frames_rviz.py"],
    deps = [
        "//src/utils:world_utils",
        "//tools/world:edit_frames_rviz_lib",
        "@com_google_absl_py//absl/testing:absltest",
        "@intrinsic-core//intrinsic_sdk/intrinsic/math/python:data_types",
        "@intrinsic-core//intrinsic_sdk/intrinsic/math/python:proto_conversion",
        "@intrinsic_apis//intrinsic/world/proto:object_world_updates_py_pb2",
    ],
)

py_test(
    name = "test_execution_utils",
    srcs = ["test_execution_utils.py"],
    deps = [
        "//src/core:types",
        "//src/utils:execution_utils",
        "@com_google_absl_py//absl/testing:absltest",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:execution",
    ],
)

py_test(
    name = "test_world_configs",
    srcs = ["test_world_configs.py"],
    data = [
        ":pinch_gripper_service_asset_info",
        "//:BUILD",
        "//configs:all_configs",
    ],
    deps = [
        ":hal_adio_part_config_py_pb2",
        ":hal_arm_part_config_py_pb2",
        ":hal_force_torque_sensor_part_config_py_pb2",
        ":hardware_module_config_py_pb2",
        ":ur_module_config_py_pb2",
        "//src/core:config",
        "//third_party/intrinsic_moveit/proto:moveit_planning_service_py_pb2",
        "//tools/world:apply_scene_updates_lib",
        "@com_google_absl_py//absl/testing:absltest",
        "@com_google_protobuf//:protobuf_python",
        "@intrinsic-core//intrinsic_perception/intrinsic/perception/skills/calibration:sample_calibration_poses_py_pb2",
        "@intrinsic_apis//intrinsic/assets/build_defs:asset_py_pb2",
        "@intrinsic_apis//intrinsic/assets/services/proto:service_manifest_py_pb2",
        "@intrinsic_apis//intrinsic/icon/server/config:icon_main_config_py_pb2",
        "@intrinsic_apis//intrinsic/perception/proto/v1:camera_config_py_pb2",
        "@intrinsic_apis//intrinsic/world/proto:object_world_updates_py_pb2",
    ],
)

py_test(
    name = "test_calibrate_camera",
    srcs = ["test_calibrate_camera.py"],
    deps = [
        "//tools/calibration:calibrate_camera_lib",
        "//tools/world:apply_scene_updates_lib",
        "@com_google_absl_py//absl/testing:absltest",
        "@intrinsic_apis//intrinsic/perception/proto/v1:camera_to_robot_calibration_py_pb2",
        "@intrinsic_apis//intrinsic/world/proto:object_world_updates_py_pb2",
    ],
)

py_test(
    name = "test_sample_calibration_poses",
    srcs = ["test_sample_calibration_poses.py"],
    deps = [
        "//tools/calibration:sample_calibration_poses_lib",
        "@com_google_absl_py//absl/testing:absltest",
    ],
)

py_test(
    name = "test_update_robot_kinematics",
    srcs = ["test_update_robot_kinematics.py"],
    deps = [
        "//tools/calibration:update_robot_kinematics_lib",
        "@com_github_grpc_grpc//src/python/grpcio/grpc:grpcio",
        "@com_google_absl_py//absl/testing:absltest",
        "@intrinsic-core//intrinsic_runtime/intrinsic/world/service/robot_calibration:robot_update_service_py_pb2",
        "@intrinsic-core//intrinsic_runtime/intrinsic/world/service/robot_calibration:robot_update_service_py_pb2_grpc",
    ],
)

py_test(
    name = "test_config",
    srcs = ["test_config.py"],
    data = ["//configs:all_configs"],
    deps = [
        "//src:omts_app",
        "//src/core:config",
        "//src/core:types",
        "//src/hardware:grasp_planners",
        "//src/hardware:grasping",
        "@ai_intrinsic_sdks_pip_deps//pyyaml",
        "@com_google_absl_py//absl:app",
        "@com_google_absl_py//absl/testing:absltest",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:execution",
    ],
)

py_test(
    name = "test_dynamic_frame_calculator",
    srcs = ["test_dynamic_frame_calculator.py"],
    deps = [
        "//src/utils:dynamic_frame_calculator",
        "//src/utils:math_utils",
        "//src/utils:random_placement",
        "//src/utils:script_utils",
        "@com_google_absl_py//absl/testing:absltest",
        "@intrinsic-core//intrinsic_sdk/intrinsic/math/python:data_types",
    ],
)

py_test(
    name = "test_inspect_world",
    srcs = ["test_inspect_world.py"],
    deps = [
        "//tools/world:inspect_world_lib",
        "@com_google_absl_py//absl/testing:absltest",
    ],
)

py_test(
    name = "test_model_glbs",
    srcs = ["test_model_glbs.py"],
    data = [
        "//models/banana:banana_filegroup",
        "//models/banana_scanned:banana_scanned_filegroup",
        "//models/bracket:bracket_filegroup",
        "//models/camera_mount:camera_mount_filegroup",
        "//models/omts_enclosure:omts_enclosure_filegroup",
        "//models/orbbec_iso50_mount:orbbec_iso50_mount_filegroup",
        "//models/pliers_scanned:pliers_scanned_filegroup",
        "//models/raw_stock_2x3x5:raw_stock_2x3x5_filegroup",
        "//models/schunk_egp_64nnb:schunk_egp_64nnb_filegroup",
    ],
    deps = [
        "@com_google_absl_py//absl/testing:absltest",
    ],
)

py_test(
    name = "test_robotiq_hande_sdf",
    srcs = ["test_robotiq_hande_sdf.py"],
    data = [
        "//configs:all_configs",
        "@intrinsic-core//intrinsic_control/intrinsic/models/assets/standard_tooling/robotiq_hande",
    ],
    deps = [
        "@ai_intrinsic_sdks_pip_deps//pyyaml",
        "@com_google_absl_py//absl/testing:absltest",
    ],
)
