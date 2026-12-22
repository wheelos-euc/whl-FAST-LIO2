#!/usr/bin/env python3
"""Replay a synthetic stationary room through one installed product runtime.

Run with the FAST runtime's setup.bash sourced, inside an IPC/network-private
container. This checks installation and replay plumbing, not sensor calibration
or real-world mapping accuracy. Geometry and tolerances come from
modules/fast_lio2/core/fast_lio2_runtime_core_test.cc.
"""

import argparse
import json
import math
import os
import signal
import subprocess
import time
from pathlib import Path

from google.protobuf import descriptor_pb2, descriptor_pool, message_factory
from pycyber import record
from pycyber.proto import record_pb2

FRAMES = 30
PREFIX = "/runtime_test"


def require(condition, message):
    if not condition:
        raise AssertionError(message)


def schemas(path):
    pool = descriptor_pool.DescriptorPool()
    files = {
        file.name: file
        for file in descriptor_pb2.FileDescriptorSet.FromString(path.read_bytes()).file
    }

    def add(name):
        file = files[name]
        for dependency in file.dependency:
            add(dependency)
        pool.Add(file)

    for name in files:
        add(name)
    return pool


def message(pool, name):
    return message_factory.GetMessageClass(pool.FindMessageTypeByName(name))


def proto_desc(pool, file):
    result = message(pool, "apollo.cyber.proto.ProtoDesc")()
    result.desc = file.serialized_pb
    for dependency in file.dependencies:
        result.dependencies.add().ParseFromString(proto_desc(pool, dependency))
    return result.SerializeToString()


def make_record(pool, path):
    cloud_type = message(pool, "apollo.drivers.PointCloud")
    imu_type = message(pool, "apollo.drivers.gnss.Imu")
    events = []
    for frame in range(FRAMES):
        start = 10_000_000_000 + frame * 100_000_000
        cloud = cloud_type(frame_id="lidar", height=1, width=663, is_dense=True)
        cloud.header.timestamp_sec = start / 1e9
        cloud.measurement_time = start / 1e9
        for u in range(-8, 9):
            for v in range(-6, 7):
                for plane in range(3):
                    cloud.point.add(
                        x=4.0 if plane == 0 else u * 0.3,
                        y=3.0 if plane == 1 else (u if plane == 0 else v) * 0.3,
                        z=-1.2 if plane == 2 else v * 0.2,
                        intensity=1,
                        timestamp=start + 99_000_000 * len(cloud.point) // 662,
                    )
        events.append((start + 99_000_000, PREFIX + "/points", cloud))
        for index in range(1, 11):
            timestamp = start + index * 10_000_000
            imu = imu_type()
            # Exercise the adapter's explicit Unix header-time input contract.
            imu.header.timestamp_sec = timestamp / 1e9
            imu.header.frame_id = "imu"
            imu.angular_velocity.x = 0.01
            imu.angular_velocity.y = -0.005
            imu.angular_velocity.z = 0.002
            imu.linear_acceleration.x = 0.0
            imu.linear_acceleration.y = 0.0
            imu.linear_acceleration.z = 9.81
            events.append((timestamp, PREFIX + "/imu", imu))
    with record.RecordWriter() as writer:
        require(writer.open(str(path)), "cannot create input record")
        for topic, cls in (("/points", cloud_type), ("/imu", imu_type)):
            require(
                writer.write_channel(
                    PREFIX + topic,
                    cls.DESCRIPTOR.full_name,
                    proto_desc(pool, cls.DESCRIPTOR.file),
                ),
                "cannot write channel descriptor",
            )
        for timestamp, topic, value in sorted(events, key=lambda item: item[0]):
            require(
                writer.write_message(topic, value.SerializeToString(), timestamp),
                "cannot write fixture message",
            )


CONFIG = """
pointcloud_topic: "/runtime_test/points"
imu_topic: "/runtime_test/imu"
imu_message_type: RAW_GNSS_IMU
timestamp_mode: MESSAGE_TIME
localization_topic: "/runtime_test/pose"
odometry_topic: "/runtime_test/odometry"
metrics_topic: "/runtime_test/metrics"
cloud_registered_topic: "/runtime_test/registered"
map_topic: "/runtime_test/map"
publish_registered_cloud: true
publish_map: true
map_publish_interval_sec: 0.1
point_filter_num: 1
blind: 0.1
filter_size_surf: 0.2
filter_size_map: 0.2
det_range: 20
cube_side_length: 200
max_iteration: 4
max_pending_pointcloud_frames: 100
initial_rotation_lidar_to_imu_qx: 0
initial_rotation_lidar_to_imu_qy: 0
initial_rotation_lidar_to_imu_qz: 0
initial_rotation_lidar_to_imu_qw: 1
initial_translation_lidar_to_imu_x: 0.1
initial_translation_lidar_to_imu_y: -0.03
initial_translation_lidar_to_imu_z: 0.04
extrinsic_est_en: false
"""


def stop(process):
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
    try:
        process.wait(timeout=15)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGKILL)
        process.wait(timeout=5)
        raise AssertionError(f"process {process.pid} did not stop cleanly")
    require(process.returncode == 0, f"process {process.pid}: {process.returncode}")


def loaded_libraries(process, root):
    result = {}
    require(
        Path(f"/proc/{process.pid}/exe").resolve().parent.parent == root,
        "mainboard outside selected runtime",
    )
    for line in Path(f"/proc/{process.pid}/maps").read_text().splitlines():
        fields = line.split()
        if len(fields) < 6 or "wheelos_Umsgs" not in fields[-1]:
            continue
        path = Path(fields[-1])
        result.setdefault(path.name, set()).add(str(path))
    require(result, "no WheelOS message libraries in mainboard")
    require(all(len(paths) == 1 for paths in result.values()), "duplicate message DSO")
    for paths in result.values():
        require(
            Path(next(iter(paths))).is_relative_to(root),
            f"message library outside product root: {paths}",
        )
    result = {name: sorted(paths) for name, paths in result.items()}
    return result


def inspect(pool, paths):
    counts = {}
    metrics = []
    poses = []
    map_points = 0
    for path in paths:
        with record.RecordReader(str(path)) as reader:
            header = record_pb2.Header.FromString(reader.get_headerstring())
            require(header.is_complete, f"incomplete output: {path}")
            for topic, data, name, _ in reader.read_messages():
                value = message(pool, name).FromString(data)
                counts[topic] = counts.get(topic, 0) + 1
                if topic == PREFIX + "/metrics":
                    metrics.append(value)
                elif topic == PREFIX + "/pose":
                    poses.append(value)
                elif topic == PREFIX + "/map":
                    map_points = max(map_points, len(value.point))
                    require(
                        all(
                            math.isfinite(coordinate)
                            for point in value.point
                            for coordinate in (point.x, point.y, point.z)
                        ),
                        "non-finite map point",
                    )
    require(metrics and poses and map_points, f"missing replay outputs: {counts}")
    last = metrics[-1]
    require(last.lidar_frames_received == FRAMES, "not all input scans arrived")
    require(last.imu_messages_received == FRAMES * 10, "not all IMUs arrived")
    require(last.dropped_pointcloud_frames == 0, "dropped scans")
    require(last.dropped_imu_messages == 0, "dropped IMUs")
    require(last.synced_frames_processed >= 4, "scan matching never progressed")
    require(
        last.scan_match_valid and last.effective_feature_count >= 20, "invalid match"
    )
    norms = [
        math.sqrt(
            sum(getattr(pose.pose.position, axis) ** 2 for axis in ("x", "y", "z"))
        )
        for pose in poses
    ]
    require(
        all(math.isfinite(norm) and norm < 0.02 for norm in norms), "stationary drift"
    )
    return {
        "fixture": "stationary-room-v1",
        "input_scans": FRAMES,
        "matched_frames": last.synced_frames_processed,
        "map_points": map_points,
        "max_position_norm_m": max(norms),
        "output_counts": counts,
    }


def run(args):
    work = args.outdir.resolve()
    work.mkdir(parents=True, exist_ok=False)
    pool = schemas(args.schemas)
    make_record(pool, work / "input.record")
    root = args.fast.resolve()
    config = work / "fast_lio2.pb.txt"
    config.write_text(CONFIG)
    dag = (root / "dag/fast_lio2/fast_lio2.dag").read_text()
    default_config = '"conf/fast_lio2/fast_lio2.pb.txt"'
    require(dag.count(default_config) == 1, "unexpected packaged DAG configuration")
    missing_config = work / "missing-extrinsic.pb.txt"
    missing_config.write_text("")
    missing_dag = work / "missing-extrinsic.dag"
    missing_dag.write_text(dag.replace(default_config, json.dumps(str(missing_config))))
    dag = dag.replace(default_config, json.dumps(str(config)))
    if args.combined:
        dag = 'module_config { module_library: "libvanjeelidar_component.so" }\n' + dag
    (work / "replay.dag").write_text(dag)
    env = dict(
        os.environ,
        WHEELOS_RUNTIME_ROOT=str(root),
        LD_LIBRARY_PATH=str(root / "lib"),
    )
    env.update(CYBER_IP="127.0.0.1", CYBER_DOMAIN_ID="173", GLOG_logtostderr="1")
    with (work / "missing-extrinsic.log").open("wb") as output:
        rejected = subprocess.run(
            [str(root / "bin/mainboard"), "-d", missing_dag],
            cwd=work,
            env=env,
            stdout=output,
            stderr=subprocess.STDOUT,
            timeout=30,
            check=False,
        )
    require(rejected.returncode != 0, "missing extrinsic must reject startup")
    require(
        "requires an explicit complete lidar-to-imu extrinsic"
        in (work / "missing-extrinsic.log").read_text(),
        "default configuration did not reject missing extrinsic",
    )
    (work / "invalid.so").write_text("not a shared library")
    (work / "invalid.dag").write_text(
        "module_config { module_library: "
        + json.dumps(str(work / "invalid.so"))
        + " }\n"
    )
    with (work / "invalid-library.log").open("wb") as output:
        rejected = subprocess.run(
            [str(root / "bin/mainboard"), "-d", str(work / "invalid.dag")],
            cwd=work,
            env=env,
            stdout=output,
            stderr=subprocess.STDOUT,
            timeout=10,
            check=False,
        )
    require(rejected.returncode != 0, "dlopen failure must reject startup")
    require(
        "Failed to load module library:" in (work / "invalid-library.log").read_text(),
        "negative case did not reach the library-load failure",
    )
    processes = []

    def start(name, command):
        with (work / f"{name}.log").open("wb") as output:
            process = subprocess.Popen(
                [str(arg) for arg in command],
                cwd=work,
                env=env,
                stdout=output,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
        processes.append(process)
        return process

    try:
        recorder = start(
            "record",
            [
                root / "bin/cyber_recorder",
                "record",
                "-o",
                "./output.record",
                "-c",
                PREFIX + "/pose",
                "-c",
                PREFIX + "/metrics",
                "-c",
                PREFIX + "/map",
            ],
        )
        mainboard = start(
            "mainboard",
            [root / "bin/mainboard", "-d", work / "replay.dag"],
        )
        deadline = time.monotonic() + 30
        while (
            "FAST-LIO2 component started." not in (work / "mainboard.log").read_text()
        ):
            require(mainboard.poll() is None, "mainboard exited before readiness")
            require(time.monotonic() < deadline, "FAST startup timed out")
            time.sleep(0.1)
        libraries = loaded_libraries(mainboard, root)
        player = start(
            "play",
            [
                root / "bin/cyber_recorder",
                "play",
                "-f",
                "./input.record",
                "-r",
                "0.25",
            ],
        )
        require(player.wait(timeout=90) == 0, "record playback failed")
        time.sleep(2)
        require(mainboard.poll() is None, "mainboard died during replay")
        stop(mainboard)
        stop(recorder)
        result = inspect(pool, sorted(work.glob("output.record.*")))
        result["message_libraries"] = libraries
        result["same_process_driver_load"] = args.combined
        (work / "result.json").write_text(json.dumps(result, indent=2) + "\n")
        print(json.dumps(result))
    finally:
        errors = []
        for process in reversed(processes):
            if process.poll() is None:
                try:
                    stop(process)
                except AssertionError as error:
                    errors.append(str(error))
        require(not errors, "; ".join(errors))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("fast", "schemas", "outdir"):
        parser.add_argument("--" + name, type=Path, required=True)
    parser.add_argument("--combined", action="store_true")
    run(parser.parse_args())
