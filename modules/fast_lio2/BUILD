load("@flatbuffers//:build_defs.bzl", "flatbuffer_cc_library")
load("@rules_cc//cc:defs.bzl", "cc_binary", "cc_library", "cc_test")
load("@wheelos_core//runtime:runtime.bzl", "runtime_module")

package(default_visibility = ["//visibility:public"])

exports_files(["conf/cyber.pb.conf"])

FAST_LIO2_COPTS = [
    "-std=c++17",
    "-fopenmp",
    '-DMODULE_NAME=\\"fast_lio2\\"',
    '-DROOT_DIR=\\\"/tmp/whl_fast_lio2/\\\"',
]

FAST_LIO2_LINKOPTS = [
    "-lgomp",
]

cc_library(
    name = "fast_lio2_adapter",
    srcs = [
        "adapter/corrected_imu_adapter.cc",
        "adapter/pointcloud_view_adapter.cc",
        "adapter/raw_imu_adapter.cc",
        "adapter/sensor_contract.cc",
        "adapter/vanjee_imu_adapter.cc",
    ],
    hdrs = [
        "adapter/corrected_imu_adapter.h",
        "adapter/pointcloud_view_adapter.h",
        "adapter/raw_imu_adapter.h",
        "adapter/runtime_data.h",
        "adapter/sensor_contract.h",
        "adapter/vanjee_imu_adapter.h",
        "core/include/color.h",
        "core/include/common_lib.h",
        "core/include/scope_timer.hpp",
        "core/include/so3_math.h",
        "core/ros_compat.h",
    ],
    copts = FAST_LIO2_COPTS,
    includes = [
        "core",
        "core/include",
        "core/include/LI_init",
        "core/include/ikd-Tree",
    ],
    deps = [
        "//modules/fast_lio2/proto:fast_lio2_pointcloud_wire",
        "//modules/fast_lio2/proto:fast_lio2_runtime_conf_cc_proto",
        "//modules/fast_lio2/proto:vanjee_imu_wire_cc_proto",
        "@eigen",
        "@local_config_pcl//:common",
        "@wheelos_core//cyber",
        "@wheelos_msgs//wheelos_msgs/localization_msgs:imu_cc_proto",
        "@wheelos_msgs//wheelos_msgs/sensor_msgs:imu_cc_proto",
        "@wheelos_msgs//wheelos_msgs/sensor_msgs:pointcloud_cc_proto",
    ],
)

cc_test(
    name = "vanjee_imu_adapter_test",
    srcs = ["adapter/vanjee_imu_adapter_test.cc"],
    copts = FAST_LIO2_COPTS,
    deps = [
        ":fast_lio2_adapter",
        "//modules/fast_lio2/proto:vanjee_imu_wire_cc_proto",
    ],
)

cc_test(
    name = "raw_imu_adapter_test",
    srcs = ["adapter/raw_imu_adapter_test.cc"],
    copts = FAST_LIO2_COPTS,
    deps = [":fast_lio2_adapter"],
)

cc_test(
    name = "corrected_imu_adapter_test",
    srcs = ["adapter/corrected_imu_adapter_test.cc"],
    copts = FAST_LIO2_COPTS,
    deps = [":fast_lio2_adapter"],
)

cc_test(
    name = "pointcloud_view_adapter_test",
    srcs = ["adapter/pointcloud_view_adapter_test.cc"],
    copts = FAST_LIO2_COPTS,
    deps = [
        ":fast_lio2_adapter",
        "//modules/fast_lio2/proto:fast_lio2_pointcloud_wire",
    ],
)

cc_library(
    name = "fast_lio2_runtime_core",
    srcs = [
        "core/fast_lio2_runtime_core.cc",
        "core/include/ikd-Tree/ikd_Tree.cpp",
    ],
    hdrs = glob([
        "core/*.h",
        "core/include/**/*.h",
        "core/include/**/*.hpp",
    ]),
    copts = FAST_LIO2_COPTS,
    linkopts = FAST_LIO2_LINKOPTS,
    deps = [
        ":fast_lio2_adapter",
        "//modules/fast_lio2/proto:fast_lio2_runtime_conf_cc_proto",
        "//modules/fast_lio2/proto:fast_lio2_runtime_status_cc_proto",
        "@eigen",
        "@local_config_pcl//:common",
        "@local_config_pcl//:filters",
        "@local_config_pcl//:io",
        "@local_config_pcl//:kdtree",
        "@wheelos_core//cyber",
        "@wheelos_msgs//wheelos_msgs/sensor_msgs:pointcloud_cc_proto",
    ],
)

cc_library(
    name = "fast_lio2_component_lib",
    srcs = ["component/fast_lio2_component.cc"],
    hdrs = ["component/fast_lio2_component.h"],
    copts = FAST_LIO2_COPTS,
    deps = [
        ":fast_lio2_adapter",
        ":fast_lio2_runtime_core",
        "//modules/fast_lio2/proto:fast_lio2_conf_cc_proto",
        "//modules/fast_lio2/proto:fast_lio2_metrics_cc_proto",
        "//modules/fast_lio2/proto:fast_lio2_runtime_conf_cc_proto",
        "@eigen",
        "@wheelos_core//cyber",
        "@wheelos_msgs//wheelos_msgs/localization_msgs:imu_cc_proto",
        "@wheelos_msgs//wheelos_msgs/localization_msgs:localization_cc_proto",
        "@wheelos_msgs//wheelos_msgs/sensor_msgs:imu_cc_proto",
        "@wheelos_msgs//wheelos_msgs/sensor_msgs:pointcloud_cc_proto",
    ],
    alwayslink = True,
)

cc_test(
    name = "fast_lio2_runtime_core_test",
    srcs = ["core/fast_lio2_runtime_core_test.cc"],
    copts = FAST_LIO2_COPTS,
    linkopts = FAST_LIO2_LINKOPTS,
    deps = [":fast_lio2_runtime_core"],
)

cc_binary(
    name = "libfast_lio2_component.so",
    linkshared = True,
    linkstatic = False,
    deps = [":fast_lio2_component_lib"],
)

runtime_module(
    name = "module",
    components = [":libfast_lio2_component.so"],
    files = {
        "conf/fast_lio2.pb.txt": "conf/fast_lio2/fast_lio2.pb.txt",
        "dag/fast_lio2.dag": "dag/fast_lio2/fast_lio2.dag",
        "launch/fast_lio2.launch": "launch/fast_lio2/fast_lio2.launch",
    },
    module_name = "fast_lio2",
)

filegroup(
    name = "runtime_data",
    srcs = glob([
        "conf/cyber.pb.conf",
        "conf/fast_lio2.pb.txt",
        "dag/**",
        "launch/**",
    ]),
)
