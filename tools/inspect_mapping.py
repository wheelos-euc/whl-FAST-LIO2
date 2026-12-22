#!/usr/bin/env python3
"""Export diagnostics, point-cloud slices, and live replay video from a FAST-LIO2 Cyber record.

Reads output messages written by `cyber_recorder record` (pose, metrics,
cloud_registered, and optional map) using embedded protobuf descriptors or an
explicit --schemas FileDescriptorSet. Requires the selected runtime's
setup.bash to be sourced so pycyber is importable.
"""

import argparse
import csv
import json
import math
import subprocess
import sys
from pathlib import Path

import numpy as np

DEFAULT_POSE_TOPIC = "/apollo/localization/fast_lio2/pose"
DEFAULT_METRICS_TOPIC = "/apollo/localization/fast_lio2/metrics"
DEFAULT_CLOUD_TOPIC = "/apollo/localization/fast_lio2/cloud_registered"
DEFAULT_MAP_TOPIC = "/apollo/localization/fast_lio2/map"


def expand_records(inputs):
    paths = []
    for raw in inputs:
        path = Path(raw)
        if path.is_dir():
            matches = sorted(path.glob("*.record.*"))
            if not matches:
                matches = sorted(path.glob("*.record"))
            paths.extend(matches)
        elif any(ch in raw for ch in "*?["):
            paths.extend(sorted(Path().glob(raw)))
        elif path.is_file():
            paths.append(path)
        else:
            raise FileNotFoundError(f"record input not found: {raw}")
    unique = []
    seen = set()
    for p in paths:
        rp = p.resolve()
        if rp not in seen:
            seen.add(rp)
            unique.append(rp)
    if not unique:
        raise FileNotFoundError(f"no Cyber record files found in: {inputs}")
    return unique


def compute_scene_bounds(pts, quantile_low=2.0, quantile_high=98.0, pad_m=1.0):
    """Robustly frame the dominant scene without being blown up by distant outliers."""
    if len(pts) == 0:
        return (-10.0, -10.0, -1.0), (10.0, 10.0, 3.0)
    lo = np.percentile(pts[:, :3], quantile_low, axis=0) - pad_m
    hi = np.percentile(pts[:, :3], quantile_high, axis=0) + pad_m
    for axis in range(3):
        if hi[axis] - lo[axis] < 1.0:
            mid = 0.5 * (lo[axis] + hi[axis])
            lo[axis] = mid - 0.5
            hi[axis] = mid + 0.5
    return tuple(float(v) for v in lo), tuple(float(v) for v in hi)


def project_3d(pts, cam_target, yaw, pitch, fov_px, cx, cy, dist):
    """Project world XYZ points onto a 2D pixel plane with perspective depth."""
    c = pts - cam_target
    cyaw, syaw = math.cos(yaw), math.sin(yaw)
    cp, sp = math.cos(pitch), math.sin(pitch)
    x1 = c[:, 0] * cyaw + c[:, 1] * syaw
    y1 = -c[:, 0] * syaw + c[:, 1] * cyaw
    z1 = c[:, 2]
    right = y1
    up = z1 * cp - x1 * sp
    depth = dist - (x1 * cp + z1 * sp)
    valid = depth > 0.5
    u = (cx + fov_px * right[valid] / depth[valid]).astype(np.int32)
    v = (cy - fov_px * up[valid] / depth[valid]).astype(np.int32)
    return u, v, depth[valid], valid


def revisit_z_stats(times, positions, min_dt_sec=30.0, max_dist_m=0.25, stride=5):
    """Measure vertical consistency when the trajectory revisits a location."""
    if len(positions) < 20 or len(times) != len(positions):
        return {}
    abs_dz = []
    for i in range(0, len(positions), max(1, stride)):
        later = np.where(times - times[i] >= min_dt_sec)[0]
        if len(later) == 0:
            continue
        dists = np.linalg.norm(positions[later] - positions[i], axis=1)
        min_idx = int(np.argmin(dists))
        if dists[min_idx] < max_dist_m:
            abs_dz.append(abs(float(positions[later[min_idx], 2] - positions[i, 2])) * 100.0)
    if not abs_dz:
        return {"pairs": 0}
    arr = np.asarray(abs_dz, dtype=np.float64)
    return {
        "pairs": int(len(arr)),
        "min_dt_sec": min_dt_sec,
        "max_dist_m": max_dist_m,
        "median_abs_dz_cm": round(float(np.median(arr)), 2),
        "p95_abs_dz_cm": round(float(np.percentile(arr, 95)), 2),
        "max_abs_dz_cm": round(float(np.max(arr)), 2),
    }


def summarize_trajectory(pose_rows):
    """Compute core trajectory metrics from sorted [t, x, y, z, qx, qy, qz, qw] rows."""
    from scipy.spatial.transform import Rotation

    arr = np.asarray(pose_rows, dtype=np.float64)
    t = arr[:, 0] - arr[0, 0]
    pos = arr[:, 1:4]
    rpy = Rotation.from_quat(arr[:, 4:8]).as_euler("xyz", degrees=True)
    steps = np.linalg.norm(np.diff(pos, axis=0), axis=1)
    dt = np.maximum(np.diff(t), 1e-6)
    speeds = steps / dt
    return (
        {
            "samples": int(len(arr)),
            "duration_s": round(float(t[-1]), 2),
            "path_length_m": round(float(steps.sum()), 3),
            "start_end_dist_m": round(float(np.linalg.norm(pos[-1] - pos[0])), 3),
            "start_end_dz_cm": round(float((pos[-1, 2] - pos[0, 2]) * 100.0), 2),
            "z_range_cm": round(float((pos[:, 2].max() - pos[:, 2].min()) * 100.0), 2),
            "roll_std_deg": round(float(rpy[:, 0].std()), 2),
            "pitch_std_deg": round(float(rpy[:, 1].std()), 2),
            "speed_median_mps": round(float(np.median(speeds)), 3),
            "speed_p95_mps": round(float(np.percentile(speeds, 95)), 3),
            "speed_max_mps": round(float(np.max(speeds)), 3),
            "revisit": revisit_z_stats(t, pos),
        },
        t,
        pos,
        rpy,
    )


def load_schema_pool(schemas_path):
    from google.protobuf import descriptor_pb2, descriptor_pool

    pool = descriptor_pool.DescriptorPool()
    if schemas_path is None:
        return pool
    files = {
        file.name: file
        for file in descriptor_pb2.FileDescriptorSet.FromString(schemas_path.read_bytes()).file
    }

    def add(name):
        try:
            pool.FindFileByName(name)
            return
        except KeyError:
            pass
        fdesc = files[name]
        for dep in fdesc.dependency:
            add(dep)
        pool.Add(fdesc)

    for name in files:
        add(name)
    return pool


def make_descriptor_registrar(pool):
    from google.protobuf import descriptor_pb2, descriptor_pool, message_factory

    # Try locating ProtoDesc via a temporary pool from bundled pycyber if present,
    # otherwise fall back to parsing from the provided pool.
    def resolve_proto_desc_cls():
        try:
            return message_factory.GetMessageClass(
                pool.FindMessageTypeByName("apollo.cyber.proto.ProtoDesc")
            )
        except KeyError:
            pass
        try:
            from pycyber.proto import proto_desc_pb2

            return proto_desc_pb2.ProtoDesc
        except ImportError:
            return None

    proto_desc_cls = resolve_proto_desc_cls()

    def register_node(desc):
        for dep in desc.dependencies:
            register_node(dep)
        proto = descriptor_pb2.FileDescriptorProto.FromString(desc.desc)
        try:
            pool.FindFileByName(proto.name)
        except KeyError:
            pool.Add(proto)

    def register_channel(reader, topic):
        if proto_desc_cls is None:
            return
        raw = reader.get_protodesc(topic)
        if not raw:
            return
        register_node(proto_desc_cls.FromString(raw))

    return register_channel


def load_messages(rec_paths, pool, topics, voxel_m, max_range_m):
    from google.protobuf import message_factory
    from pycyber import record

    register_channel = make_descriptor_registrar(pool)
    counts = {}
    stage_counts = {}
    metrics_rows = []
    poses = {}
    voxels = {}
    last_local_map = None
    last_local_map_ts = None
    scans_for_media = []

    pose_topic, metrics_topic, cloud_topic, map_topic = (
        topics["pose"],
        topics["metrics"],
        topics["cloud"],
        topics["map"],
    )

    msg_classes = {}

    def get_cls(name):
        if name not in msg_classes:
            try:
                desc = pool.FindMessageTypeByName(name)
            except KeyError as exc:
                raise RuntimeError(
                    f"message descriptor {name!r} unavailable; pass --schemas <runtime_replay_schema.pb>"
                ) from exc
            msg_classes[name] = message_factory.GetMessageClass(desc)
        return msg_classes[name]

    for path in rec_paths:
        with record.RecordReader(str(path)) as reader:
            for topic in reader.get_channellist():
                if topic in topics.values():
                    register_channel(reader, topic)
            for topic, data, name, _ in reader.read_messages():
                if topic not in topics.values():
                    continue
                counts[topic] = counts.get(topic, 0) + 1
                msg = get_cls(name).FromString(data)
                if topic == metrics_topic:
                    stage_counts[msg.stage] = stage_counts.get(msg.stage, 0) + 1
                    metrics_rows.append(
                        {
                            "lidar_frames_received": int(msg.lidar_frames_received),
                            "imu_messages_received": int(msg.imu_messages_received),
                            "synced_frames_processed": int(msg.synced_frames_processed),
                            "dropped_pointcloud_frames": int(msg.dropped_pointcloud_frames),
                            "dropped_imu_messages": int(msg.dropped_imu_messages),
                            "last_lidar_timestamp_sec": float(msg.last_lidar_timestamp_sec),
                            "last_processing_latency_ms": float(msg.last_processing_latency_ms),
                            "mean_point_to_plane_residual": float(msg.mean_point_to_plane_residual),
                            "effective_feature_count": int(msg.effective_feature_count),
                            "map_point_count": int(msg.map_point_count),
                            "scan_match_valid": int(msg.scan_match_valid),
                            "stage": msg.stage,
                            "tracking_status": msg.tracking_status,
                            "reject_reason": msg.reject_reason,
                            "scan_match_inlier_ratio": float(msg.scan_match_inlier_ratio),
                            "scan_match_delta_rotation_deg": float(msg.scan_match_delta_rotation_deg),
                            "scan_match_delta_translation_m": float(msg.scan_match_delta_translation_m),
                            "extrinsic_qx": float(msg.extrinsic_qx),
                            "extrinsic_qy": float(msg.extrinsic_qy),
                            "extrinsic_qz": float(msg.extrinsic_qz),
                            "extrinsic_qw": float(msg.extrinsic_qw),
                            "extrinsic_tx_m": float(msg.extrinsic_tx_m),
                            "extrinsic_ty_m": float(msg.extrinsic_ty_m),
                            "extrinsic_tz_m": float(msg.extrinsic_tz_m),
                            "gravity_norm_mps2": float(msg.gravity_norm_mps2),
                        }
                    )
                elif topic == pose_topic:
                    ts = msg.measurement_time if msg.HasField("measurement_time") else msg.header.timestamp_sec
                    p = msg.pose.position
                    q = msg.pose.orientation
                    poses[float(ts)] = (float(ts), p.x, p.y, p.z, q.qx, q.qy, q.qz, q.qw)
                elif topic == cloud_topic:
                    ts = msg.measurement_time if msg.HasField("measurement_time") else msg.header.timestamp_sec
                    pts = np.array(
                        [
                            (pt.x, pt.y, pt.z)
                            for pt in msg.point
                            if math.isfinite(pt.x) and math.isfinite(pt.y) and math.isfinite(pt.z)
                        ],
                        dtype=np.float32,
                    )
                    if len(pts) == 0:
                        continue
                    if max_range_m is not None and len(poses) > 0:
                        origin = poses[max(poses)][1:4]
                        dists = np.linalg.norm(pts - np.asarray(origin, dtype=np.float32), axis=1)
                        pts = pts[dists <= max_range_m]
                    if len(pts) == 0:
                        continue
                    keys = np.floor(pts / voxel_m).astype(np.int32)
                    for i in range(len(pts)):
                        key = (int(keys[i, 0]), int(keys[i, 1]), int(keys[i, 2]))
                        if key not in voxels:
                            voxels[key] = pts[i]
                    scans_for_media.append((float(ts), pts))
                elif topic == map_topic:
                    pts = [
                        (pt.x, pt.y, pt.z)
                        for pt in msg.point
                        if math.isfinite(pt.x) and math.isfinite(pt.y) and math.isfinite(pt.z)
                    ]
                    if pts:
                        last_local_map = np.asarray(pts, dtype=np.float64)
                        last_local_map_ts = float(
                            msg.measurement_time if msg.HasField("measurement_time") else msg.header.timestamp_sec
                        )

    pose_list = [poses[k] for k in sorted(poses)]
    map_pts = np.asarray(list(voxels.values()), dtype=np.float64) if voxels else np.zeros((0, 3))
    return {
        "counts": counts,
        "stage_counts": stage_counts,
        "metrics_rows": metrics_rows,
        "pose_list": pose_list,
        "map_pts": map_pts,
        "last_local_map": last_local_map,
        "last_local_map_ts": last_local_map_ts,
        "scans": scans_for_media,
    }


def write_outputs_csv_and_pcd(outdir, pose_list, metrics_rows, map_pts, last_local_map, voxel_m):
    with (outdir / "trajectory.csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["timestamp_sec", "x_m", "y_m", "z_m", "qx", "qy", "qz", "qw"])
        w.writerows(pose_list)
    if metrics_rows:
        with (outdir / "metrics.csv").open("w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(metrics_rows[0].keys()))
            w.writeheader()
            w.writerows(metrics_rows)
    try:
        import open3d as o3d

        if len(map_pts):
            pcd = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(map_pts))
            o3d.io.write_point_cloud(str(outdir / f"map_registered_{int(round(voxel_m * 100))}cm.pcd"), pcd)
        if last_local_map is not None and len(last_local_map):
            lpcd = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(last_local_map))
            o3d.io.write_point_cloud(str(outdir / "map_local_final.pcd"), lpcd)
        return True
    except ImportError:
        print("note: open3d not installed; skipping PCD export", file=sys.stderr)
        return False


def compute_floor_stats(map_pts, z_median):
    try:
        import open3d as o3d
    except ImportError:
        return {}
    cand = map_pts[map_pts[:, 2] < z_median]
    if len(cand) < 200:
        return {}
    fpcd = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(cand))
    model, inliers = fpcd.segment_plane(0.08, 3, 1000)
    if len(inliers) < 100:
        return {}
    n = np.asarray(model[:3], dtype=np.float64)
    norm = float(np.linalg.norm(n))
    inlier_pts = cand[inliers]
    dist = np.abs(inlier_pts @ n + model[3]) / norm
    return {
        "inliers": int(len(inliers)),
        "tilt_deg": round(float(np.degrees(np.arccos(np.clip(abs(n[2]) / norm, -1.0, 1.0)))), 3),
        "sigma_cm": round(float(np.std(dist) * 100.0), 2),
        "p95_abs_cm": round(float(np.percentile(dist, 95) * 100.0), 2),
    }, model, inlier_pts


def render_static_plots(outdir, map_pts, scans, t, pos, rpy, scan_rows, t0, slice_band, bounds):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    lo, hi = bounds
    z_clip = np.clip(map_pts[:, 2], lo[2], hi[2])

    # 1. Map preview
    fig, axes = plt.subplots(2, 2, figsize=(14, 10.5), dpi=130)
    sc = axes[0, 0].scatter(map_pts[:, 0], map_pts[:, 1], c=z_clip, s=0.6, cmap="turbo", rasterized=True)
    axes[0, 0].plot(pos[:, 0], pos[:, 1], "k-", lw=1.2, label="trajectory")
    axes[0, 0].set_xlim(lo[0], hi[0]); axes[0, 0].set_ylim(lo[1], hi[1])
    axes[0, 0].set_title("Top-down XY"); axes[0, 0].set_xlabel("x (m)"); axes[0, 0].set_ylabel("y (m)")
    axes[0, 0].set_aspect("equal", adjustable="box"); axes[0, 0].grid(alpha=0.3); axes[0, 0].legend()

    axes[0, 1].scatter(map_pts[:, 0], map_pts[:, 2], c=z_clip, s=0.6, cmap="turbo", rasterized=True)
    axes[0, 1].plot(pos[:, 0], pos[:, 2], "k-", lw=1.2)
    axes[0, 1].set_xlim(lo[0], hi[0]); axes[0, 1].set_ylim(lo[2], hi[2])
    axes[0, 1].set_title("Side XZ"); axes[0, 1].set_xlabel("x (m)"); axes[0, 1].set_ylabel("z (m)"); axes[0, 1].grid(alpha=0.3)

    axes[1, 0].scatter(map_pts[:, 1], map_pts[:, 2], c=z_clip, s=0.6, cmap="turbo", rasterized=True)
    axes[1, 0].plot(pos[:, 1], pos[:, 2], "k-", lw=1.2)
    axes[1, 0].set_xlim(lo[1], hi[1]); axes[1, 0].set_ylim(lo[2], hi[2])
    axes[1, 0].set_title("Side YZ"); axes[1, 0].set_xlabel("y (m)"); axes[1, 0].set_ylabel("z (m)"); axes[1, 0].grid(alpha=0.3)

    axes[1, 1].scatter(pos[:, 0], pos[:, 1], c=t, s=6, cmap="viridis", rasterized=True)
    axes[1, 1].plot(pos[:, 0], pos[:, 1], "k-", lw=0.6, alpha=0.6)
    axes[1, 1].scatter([pos[0, 0]], [pos[0, 1]], c="lime", s=80, zorder=5, label="start")
    axes[1, 1].scatter([pos[-1, 0]], [pos[-1, 1]], c="magenta", marker="x", s=80, lw=2, zorder=5, label="end")
    axes[1, 1].set_title("Trajectory (color: elapsed s)")
    axes[1, 1].set_xlabel("x (m)"); axes[1, 1].set_ylabel("y (m)")
    axes[1, 1].set_aspect("equal", adjustable="datalim"); axes[1, 1].grid(alpha=0.3); axes[1, 1].legend()

    cbar = fig.colorbar(sc, ax=axes.ravel().tolist(), shrink=0.65, pad=0.02)
    cbar.set_label("Height z (m)")
    fig.suptitle(f"FAST-LIO2 map preview — {outdir.name}")
    fig.savefig(outdir / "map_preview.png", bbox_inches="tight")
    plt.close(fig)

    # 2. Telemetry diagnostics
    fig, axes = plt.subplots(2, 2, figsize=(13.5, 8.5), dpi=120)
    axes[0, 0].plot(t, pos[:, 2] * 100.0, lw=0.8)
    axes[0, 0].set_title("Height z vs time"); axes[0, 0].set_xlabel("t (s)"); axes[0, 0].set_ylabel("z (cm)"); axes[0, 0].grid(alpha=0.3)

    axes[0, 1].plot(t, rpy[:, 0], lw=0.7, label="roll")
    axes[0, 1].plot(t, rpy[:, 1], lw=0.7, label="pitch")
    axes[0, 1].set_title("Roll / Pitch vs time"); axes[0, 1].set_xlabel("t (s)"); axes[0, 1].set_ylabel("deg")
    axes[0, 1].grid(alpha=0.3); axes[0, 1].legend()

    if scan_rows:
        st = np.array([r["last_lidar_timestamp_sec"] for r in scan_rows]) - t0
        inl = np.array([r["scan_match_inlier_ratio"] * 100.0 for r in scan_rows])
        res = np.array([r["mean_point_to_plane_residual"] * 100.0 for r in scan_rows])
        axes[1, 0].plot(st, inl, lw=0.8, label="inlier (%)")
        ax2 = axes[1, 0].twinx()
        ax2.plot(st, res, lw=0.8, color="tab:orange", label="residual (cm)")
        axes[1, 0].set_title("Scan-to-map inlier ratio & residual")
        axes[1, 0].set_xlabel("t (s)"); axes[1, 0].set_ylabel("inlier (%)"); ax2.set_ylabel("residual (cm)")
        axes[1, 0].grid(alpha=0.3)

        for key, label in (("extrinsic_tx_m", "tx"), ("extrinsic_ty_m", "ty"), ("extrinsic_tz_m", "tz")):
            axes[1, 1].plot(st, np.array([r[key] for r in scan_rows]) * 100.0, lw=0.9, label=label)
        axes[1, 1].set_title("LiDAR→IMU translation (cm)"); axes[1, 1].set_xlabel("t (s)"); axes[1, 1].set_ylabel("cm")
        axes[1, 1].grid(alpha=0.3); axes[1, 1].legend()
    fig.tight_layout()
    fig.savefig(outdir / "diagnostics_plot.png", bbox_inches="tight")
    plt.close(fig)

    # 3. Time-colored horizontal slice + pure RANSAC floor residual map
    z_med = float(np.median(pos[:, 2]))
    z_lo, z_hi = z_med + slice_band[0], z_med + slice_band[1]
    slice_pts = []
    for idx, (ts, pts) in enumerate(scans):
        if idx % 2 != 0:
            continue
        band = pts[(pts[:, 2] >= z_lo) & (pts[:, 2] <= z_hi)]
        if len(band):
            inside = (
                (band[:, 0] >= lo[0]) & (band[:, 0] <= hi[0])
                & (band[:, 1] >= lo[1]) & (band[:, 1] <= hi[1])
            )
            b = band[inside]
            if len(b):
                slice_pts.append(np.hstack([b.astype(np.float64), np.full((len(b), 1), ts - t0)]))

    floor_result = compute_floor_stats(map_pts, z_med)
    fig, axes = plt.subplots(1, 2, figsize=(13.5, 5.6), dpi=130)
    if slice_pts:
        sp = np.vstack(slice_pts)
        sc1 = axes[0].scatter(sp[:, 0], sp[:, 1], c=sp[:, 3], s=0.8, cmap="viridis", alpha=0.85, rasterized=True)
        fig.colorbar(sc1, ax=axes[0], shrink=0.78, label="elapsed t (s)")
    axes[0].set_title(f"Horizontal slice z∈[{z_lo:.2f}, {z_hi:.2f}] m (color: time)\nCheck double walls / yaw drift")
    axes[0].set_xlabel("x (m)"); axes[0].set_ylabel("y (m)")
    axes[0].set_aspect("equal", adjustable="datalim"); axes[0].grid(alpha=0.3)

    if floor_result:
        floor_stats, model, inlier_pts = floor_result
        n = np.asarray(model[:3], dtype=np.float64)
        norm = float(np.linalg.norm(n))
        signed = (inlier_pts @ n + model[3]) / norm * 100.0
        sc2 = axes[1].scatter(inlier_pts[:, 0], inlier_pts[:, 1], c=signed, s=0.9, cmap="coolwarm", vmin=-8, vmax=8, rasterized=True)
        axes[1].set_title(f"RANSAC floor residual (tilt={floor_stats['tilt_deg']}°, σ={floor_stats['sigma_cm']} cm)")
        fig.colorbar(sc2, ax=axes[1], shrink=0.78, label="residual (cm)")
    else:
        floor_stats = {}
        axes[1].text(0.5, 0.5, "Floor RANSAC unavailable", ha="center", va="center")
    axes[1].set_xlabel("x (m)"); axes[1].set_ylabel("y (m)")
    axes[1].set_aspect("equal", adjustable="datalim"); axes[1].grid(alpha=0.3)
    fig.suptitle(f"Multi-pass geometry diagnostics — {outdir.name}")
    fig.tight_layout()
    fig.savefig(outdir / "wall_slice_diagnostics.png", bbox_inches="tight")
    plt.close(fig)
    return floor_stats


def render_video(outdir, scans, t_arr, pos_arr, rpy_arr, quat_arr, scan_rows, bounds, stride, fps, voxel_m):
    import cv2
    import matplotlib
    from scipy.spatial.transform import Rotation

    cmap = matplotlib.colormaps["turbo"]
    tlut = ((cmap(np.linspace(0, 1, 256))[:, :3] * 255).astype(np.uint8))[:, ::-1].copy()

    lo, hi = np.asarray(bounds[0], dtype=np.float64), np.asarray(bounds[1], dtype=np.float64)
    cam_target = 0.5 * (lo + hi)
    span = float(max(hi[0] - lo[0], hi[1] - lo[1], 4.0))
    dist = span * 0.92
    fov_px = 560.0
    t0 = t_arr[0]
    rel_t = t_arr - t0
    mt = np.array([r["last_lidar_timestamp_sec"] - t0 for r in scan_rows]) if scan_rows else np.array([0.0])
    minl = np.array([r["scan_match_inlier_ratio"] * 100.0 for r in scan_rows]) if scan_rows else np.array([0.0])
    mres = np.array([r["mean_point_to_plane_residual"] * 100.0 for r in scan_rows]) if scan_rows else np.array([0.0])

    W, H = 1280, 720
    out_mp4 = outdir / "mapping_live.mp4"
    ffmpeg = subprocess.Popen(
        [
            "ffmpeg", "-y", "-f", "rawvideo", "-vcodec", "rawvideo",
            "-pix_fmt", "bgr24", "-s", f"{W}x{H}", "-r", str(fps),
            "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p",
            "-preset", "fast", "-crf", "22", "-movflags", "+faststart",
            str(out_mp4),
        ],
        stdin=subprocess.PIPE,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )

    left_box = (16, 48, 796, 704)
    tr_box = (812, 48, 1264, 388)
    br_box = (812, 404, 1264, 704)
    z_floor = float(lo[2])
    z_span = max(float(hi[2] - lo[2]), 1.0)
    z_band_lo = float(np.median(pos_arr[:, 2]) + 0.15)
    z_band_hi = float(np.median(pos_arr[:, 2]) + 2.3)

    acc_map = {}
    acc_pts_list = []
    frames = 0
    total_scans = len(scans)

    def draw_line(canvas, p0, p1, color, thickness, yaw, pitch, lcx, lcy):
        pts = np.vstack([p0, p1])
        u, v, _, valid = project_3d(pts, cam_target, yaw, pitch, fov_px, lcx, lcy, dist)
        if valid.sum() == 2:
            x0, y0, x1, y1 = int(u[0]), int(v[0]), int(u[1]), int(v[1])
            if (left_box[0] <= x0 < left_box[2] and left_box[1] <= y0 < left_box[3]
                    and left_box[0] <= x1 < left_box[2] and left_box[1] <= y1 < left_box[3]):
                cv2.line(canvas, (x0, y0), (x1, y1), color, thickness, cv2.LINE_AA)

    def to_tr(xy):
        px = tr_box[0] + 10 + ((xy[:, 0] - lo[0]) / max(hi[0] - lo[0], 1e-3)) * (tr_box[2] - tr_box[0] - 20)
        py = tr_box[3] - 10 - ((xy[:, 1] - lo[1]) / max(hi[1] - lo[1], 1e-3)) * (tr_box[3] - tr_box[1] - 36)
        return px.astype(np.int32), py.astype(np.int32)

    for idx, (ts, raw_pts) in enumerate(scans):
        inside_box = (
            (raw_pts[:, 0] >= lo[0]) & (raw_pts[:, 0] <= hi[0])
            & (raw_pts[:, 1] >= lo[1]) & (raw_pts[:, 1] <= hi[1])
            & (raw_pts[:, 2] >= lo[2] - 0.5) & (raw_pts[:, 2] <= hi[2] + 0.5)
        )
        in_pts = raw_pts[inside_box]
        if len(in_pts):
            keys = np.floor(in_pts / voxel_m).astype(np.int32)
            for i in range(0, len(in_pts), 2):
                key = (int(keys[i, 0]), int(keys[i, 1]), int(keys[i, 2]))
                if key not in acc_map:
                    acc_map[key] = in_pts[i]
                    acc_pts_list.append(in_pts[i])
        if idx % stride != 0:
            continue

        ti = min(max(int(np.searchsorted(t_arr, ts)), 0), len(t_arr) - 1)
        mi = min(max(int(np.searchsorted(mt, rel_t[ti])), 0), len(mt) - 1)
        frac = rel_t[ti] / max(rel_t[-1], 1.0)
        yaw = -0.65 + 0.35 * math.sin(frac * 2.0 * math.pi)
        pitch = 0.56
        lcx = 0.5 * (left_box[0] + left_box[2])
        lcy = 0.5 * (left_box[1] + left_box[3]) + 18

        canvas = np.full((H, W, 3), (18, 21, 27), dtype=np.uint8)
        for bx0, by0, bx1, by1 in (left_box, tr_box, br_box):
            cv2.rectangle(canvas, (bx0, by0), (bx1, by1), (26, 30, 38), -1)
            cv2.rectangle(canvas, (bx0, by0), (bx1, by1), (62, 70, 84), 1)

        cv2.putText(
            canvas,
            f"FAST-LIO2 Live Mapping ({outdir.name})  |  t = {rel_t[ti]:5.1f} / {rel_t[-1]:.1f} s  ({stride * fps / 10.0:.1f}x)",
            (20, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.56, (230, 236, 245), 1, cv2.LINE_AA,
        )

        # Ground grid
        step_g = max(2, int(round(span / 8.0)))
        for gx in range(int(math.floor(lo[0])), int(math.ceil(hi[0])) + 1, step_g):
            draw_line(canvas, [gx, lo[1], z_floor], [gx, hi[1], z_floor], (40, 46, 58), 1, yaw, pitch, lcx, lcy)
        for gy in range(int(math.floor(lo[1])), int(math.ceil(hi[1])) + 1, step_g):
            draw_line(canvas, [lo[0], gy, z_floor], [hi[0], gy, z_floor], (40, 46, 58), 1, yaw, pitch, lcx, lcy)

        if acc_pts_list:
            mpts = np.asarray(acc_pts_list, dtype=np.float32)
            u, v, _, valid = project_3d(mpts, cam_target, yaw, pitch, fov_px, lcx, lcy, dist)
            ok = (u >= left_box[0] + 1) & (u < left_box[2] - 1) & (v >= left_box[1] + 1) & (v < left_box[3] - 1)
            cidx = np.clip(((mpts[valid][ok, 2] - z_floor) / z_span) * 255.0, 0, 255).astype(np.uint8)
            canvas[v[ok], u[ok]] = tlut[cidx]
        if len(in_pts):
            u, v, _, _ = project_3d(in_pts, cam_target, yaw, pitch, fov_px, lcx, lcy, dist)
            ok = (u >= left_box[0] + 1) & (u < left_box[2] - 1) & (v >= left_box[1] + 1) & (v < left_box[3] - 1)
            canvas[v[ok], u[ok]] = (80, 180, 255)
        if ti > 1:
            u, v, _, _ = project_3d(pos_arr[: ti + 1], cam_target, yaw, pitch, fov_px, lcx, lcy, dist)
            ok = (u >= left_box[0]) & (u < left_box[2]) & (v >= left_box[1]) & (v < left_box[3])
            poly = np.column_stack([u[ok], v[ok]]).reshape(-1, 1, 2)
            if len(poly) > 1:
                cv2.polylines(canvas, [poly], False, (255, 255, 0), 2, cv2.LINE_AA)
            cur = pos_arr[ti]
            rot = Rotation.from_quat(quat_arr[ti]).as_matrix()
            ax_len = max(0.5, span * 0.04)
            draw_line(canvas, cur, cur + rot[:, 0] * ax_len, (60, 60, 255), 2, yaw, pitch, lcx, lcy)
            draw_line(canvas, cur, cur + rot[:, 1] * ax_len, (60, 255, 60), 2, yaw, pitch, lcx, lcy)
            draw_line(canvas, cur, cur + rot[:, 2] * ax_len, (255, 120, 60), 2, yaw, pitch, lcx, lcy)

        cv2.putText(canvas, "3D Perspective (orange = current scan, cyan = trajectory)", (left_box[0] + 12, left_box[1] + 24), cv2.FONT_HERSHEY_SIMPLEX, 0.46, (200, 210, 225), 1, cv2.LINE_AA)

        # Top-down XY wall band
        if acc_pts_list:
            mpts = np.asarray(acc_pts_list, dtype=np.float32)
            mw = mpts[(mpts[:, 2] >= z_band_lo) & (mpts[:, 2] <= z_band_hi)]
            if len(mw):
                px, py = to_tr(mw)
                ok = (px >= tr_box[0] + 1) & (px < tr_box[2] - 1) & (py >= tr_box[1] + 28) & (py < tr_box[3] - 1)
                cidx = np.clip(((mw[ok, 2] - z_band_lo) / max(z_band_hi - z_band_lo, 0.5)) * 255.0, 0, 255).astype(np.uint8)
                canvas[py[ok], px[ok]] = tlut[cidx]
        if len(in_pts):
            iw = in_pts[(in_pts[:, 2] >= z_band_lo) & (in_pts[:, 2] <= z_band_hi)]
            if len(iw):
                px, py = to_tr(iw)
                ok = (px >= tr_box[0] + 1) & (px < tr_box[2] - 1) & (py >= tr_box[1] + 28) & (py < tr_box[3] - 1)
                canvas[py[ok], px[ok]] = (80, 180, 255)
        if ti > 1:
            px, py = to_tr(pos_arr[: ti + 1, :2])
            cv2.polylines(canvas, [np.column_stack([px, py]).reshape(-1, 1, 2)], False, (255, 255, 0), 2, cv2.LINE_AA)
            cv2.circle(canvas, (int(px[-1]), int(py[-1])), 4, (80, 255, 120), -1)
        cv2.putText(canvas, f"Top-Down XY (z in [{z_band_lo:.2f}, {z_band_hi:.2f}] m)", (tr_box[0] + 10, tr_box[1] + 20), cv2.FONT_HERSHEY_SIMPLEX, 0.43, (200, 210, 225), 1, cv2.LINE_AA)

        # Telemetry HUD
        bx, by = br_box[0] + 14, br_box[1] + 26
        hud = [
            f"Scan: {idx + 1:4d} / {total_scans}   Map voxels: {len(acc_pts_list):6d}",
            f"Pos : x={pos_arr[ti, 0]:+5.2f}m  y={pos_arr[ti, 1]:+5.2f}m  z={pos_arr[ti, 2] * 100:+5.1f}cm",
            f"RPY : R={rpy_arr[ti, 0]:+5.1f}d  P={rpy_arr[ti, 1]:+5.1f}d  Y={rpy_arr[ti, 2]:+6.1f}d",
            f"Match: inlier={minl[mi]:5.1f}%   residual={mres[mi]:4.2f} cm",
        ]
        for i, line in enumerate(hud):
            cv2.putText(canvas, line, (bx, by + i * 22), cv2.FONT_HERSHEY_SIMPLEX, 0.44, (220, 228, 240), 1, cv2.LINE_AA)

        sx0, sy0, sx1, sy1 = br_box[0] + 16, br_box[1] + 122, br_box[2] - 16, br_box[1] + 202
        cv2.rectangle(canvas, (sx0, sy0), (sx1, sy1), (18, 22, 28), -1)
        cv2.line(canvas, (sx0, (sy0 + sy1) // 2), (sx1, (sy0 + sy1) // 2), (55, 62, 74), 1)
        cv2.putText(canvas, "Roll (blue) / Pitch (orange) sway (+/-8 deg)", (sx0 + 6, sy0 + 13), cv2.FONT_HERSHEY_SIMPLEX, 0.36, (170, 180, 195), 1, cv2.LINE_AA)
        if ti > 2:
            tx_px = (sx0 + (rel_t[: ti + 1] / rel_t[-1]) * (sx1 - sx0)).astype(np.int32)
            ry = np.clip((sy0 + sy1) * 0.5 - (rpy_arr[: ti + 1, 0] / 8.0) * (sy1 - sy0) * 0.44, sy0, sy1).astype(np.int32)
            py = np.clip((sy0 + sy1) * 0.5 - (rpy_arr[: ti + 1, 1] / 8.0) * (sy1 - sy0) * 0.44, sy0, sy1).astype(np.int32)
            cv2.polylines(canvas, [np.column_stack([tx_px, ry]).reshape(-1, 1, 2)], False, (255, 165, 70), 1, cv2.LINE_AA)
            cv2.polylines(canvas, [np.column_stack([tx_px, py]).reshape(-1, 1, 2)], False, (60, 165, 255), 1, cv2.LINE_AA)

        ix0, iy0, ix1, iy1 = br_box[0] + 16, br_box[1] + 214, br_box[2] - 16, br_box[3] - 14
        cv2.rectangle(canvas, (ix0, iy0), (ix1, iy1), (18, 22, 28), -1)
        cv2.putText(canvas, "Inlier ratio (0% - 100%)", (ix0 + 6, iy0 + 13), cv2.FONT_HERSHEY_SIMPLEX, 0.36, (170, 180, 195), 1, cv2.LINE_AA)
        if mi > 2:
            mx_px = (ix0 + (mt[: mi + 1] / rel_t[-1]) * (ix1 - ix0)).astype(np.int32)
            my_px = np.clip(iy1 - (minl[: mi + 1] / 100.0) * (iy1 - iy0 - 14), iy0, iy1).astype(np.int32)
            cv2.polylines(canvas, [np.column_stack([mx_px, my_px]).reshape(-1, 1, 2)], False, (100, 235, 130), 1, cv2.LINE_AA)

        ffmpeg.stdin.write(canvas.tobytes())
        frames += 1

    ffmpeg.stdin.close()
    rc = ffmpeg.wait(timeout=120)
    if rc != 0:
        raise RuntimeError(f"ffmpeg exited with status {rc}")
    return {"path": str(out_mp4), "frames": frames, "size_mb": round(out_mp4.stat().st_size / 1e6, 2)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--records", nargs="+", required=True, help="Output record files, directories, or globs")
    parser.add_argument("--outdir", type=Path, required=True, help="Directory for exported diagnostics and media")
    parser.add_argument("--schemas", type=Path, help="Optional FileDescriptorSet protobuf schema file")
    parser.add_argument("--pose-topic", default=DEFAULT_POSE_TOPIC)
    parser.add_argument("--metrics-topic", default=DEFAULT_METRICS_TOPIC)
    parser.add_argument("--cloud-topic", default=DEFAULT_CLOUD_TOPIC)
    parser.add_argument("--map-topic", default=DEFAULT_MAP_TOPIC)
    parser.add_argument("--voxel", type=float, default=0.1, help="Voxel size in metres for accumulated map (default: 0.1)")
    parser.add_argument("--max-range", type=float, help="Optional max range in metres from pose origin to keep points")
    parser.add_argument("--slice-band", type=float, nargs=2, default=[0.8, 1.2], metavar=("Z_MIN", "Z_MAX"),
                        help="Height band relative to median pose z for horizontal slice plot (default: 0.8 1.2)")
    parser.add_argument("--video", action="store_true", help="Also render RViz-style mapping_live.mp4 (requires cv2 + ffmpeg)")
    parser.add_argument("--stride", type=int, default=3, help="Scan stride for video frames (default: 3)")
    parser.add_argument("--fps", type=int, default=20, help="Output video FPS (default: 20)")
    args = parser.parse_args()

    outdir = args.outdir.resolve()
    outdir.mkdir(parents=True, exist_ok=True)
    rec_paths = expand_records(args.records)
    pool = load_schema_pool(args.schemas)
    topics = {
        "pose": args.pose_topic,
        "metrics": args.metrics_topic,
        "cloud": args.cloud_topic,
        "map": args.map_topic,
    }
    data = load_messages(rec_paths, pool, topics, args.voxel, args.max_range)
    if not data["pose_list"] or len(data["map_pts"]) == 0:
        raise RuntimeError(f"missing pose or registered cloud messages in records; counts={data['counts']}")

    pcd_written = write_outputs_csv_and_pcd(
        outdir, data["pose_list"], data["metrics_rows"], data["map_pts"], data["last_local_map"], args.voxel
    )
    traj_summary, t, pos, rpy = summarize_trajectory(data["pose_list"])
    quat = np.asarray(data["pose_list"], dtype=np.float64)[:, 4:8]
    scan_rows = [
        r for r in data["metrics_rows"] if r["stage"] == "RUNNING" and r["last_processing_latency_ms"] > 0.0
    ]
    bounds = compute_scene_bounds(data["map_pts"], quantile_low=2.0, quantile_high=98.0, pad_m=1.0)
    t0 = float(data["pose_list"][0][0])
    floor_stats = render_static_plots(outdir, data["map_pts"], data["scans"], t, pos, rpy, scan_rows, t0, args.slice_band, bounds)

    video_info = None
    if args.video:
        video_info = render_video(
            outdir, data["scans"], t + t0, pos, rpy, quat, scan_rows, bounds, args.stride, args.fps, max(args.voxel, 0.12)
        )

    latencies = [r["last_processing_latency_ms"] for r in scan_rows]
    residuals = [r["mean_point_to_plane_residual"] for r in scan_rows]
    inliers = [r["scan_match_inlier_ratio"] for r in scan_rows]
    summary = {
        "records": [str(p) for p in rec_paths],
        "output_counts": data["counts"],
        "stage_counts": data["stage_counts"],
        "last_metrics": data["metrics_rows"][-1] if data["metrics_rows"] else {},
        "stitched_map_points": int(len(data["map_pts"])),
        "voxel_m": args.voxel,
        "pcd_written": pcd_written,
        "last_local_map_points": int(len(data["last_local_map"])) if data["last_local_map"] is not None else 0,
        "scene_bounds_xyz_m": {"min": bounds[0], "max": bounds[1]},
        "floor": floor_stats,
        "trajectory": traj_summary,
        "latency_ms": {
            "median": round(float(np.median(latencies)), 2) if latencies else None,
            "p95": round(float(np.percentile(latencies, 95)), 2) if latencies else None,
            "max": round(float(np.max(latencies)), 2) if latencies else None,
        },
        "residual_m": {
            "median": round(float(np.median(residuals)), 5) if residuals else None,
            "p95": round(float(np.percentile(residuals, 95)), 5) if residuals else None,
            "max": round(float(np.max(residuals)), 5) if residuals else None,
        },
        "inlier_ratio": {
            "start": round(float(inliers[0]), 4) if inliers else None,
            "end": round(float(inliers[-1]), 4) if inliers else None,
            "median": round(float(np.median(inliers)), 4) if inliers else None,
            "min": round(float(np.min(inliers)), 4) if inliers else None,
        },
        "video": video_info,
    }
    (outdir / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
