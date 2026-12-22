# whl-FAST-LIO2

FAST-LIO2 LiDAR/IMU mapping component for WheelOS Apollo Cyber.
It uses the official FAST-LIO `7cc4175` IKFoM estimator and ikd-tree.

Capabilities:

- LiDAR/IMU synchronization, initialization, motion compensation, pose
  estimation and incremental mapping
- Vanjee, raw GNSS IMU and corrected IMU inputs
- Pose, odometry, registered point clouds, local maps and diagnostics
- Apollo Cyber live operation or offline Cyber record replay

Loop closure, global pose optimization and production localization-map delivery
are not implemented.

## Quick start

Prerequisites: Linux, Python 3.10+, vcstool, C/C++ toolchain, CMake and Ninja.
Run commands from the repository root.

### 1. Import dependencies and build

```bash
mkdir -p pkgs
vcs import pkgs < deps.repos

python3 tools/check_build.py --dev
tools/bazelw build --config=dev --config=release --jobs=2 //:fast_lio2_runtime
```

`--config=dev` selects the local WheelOS dependencies and toolchain;
`--config=release` enables optimization. `deps.repos` pins Core and WheelOS
Msgs in ignored `pkgs/`. When changing a pin, update both the manifest and
the corresponding override in `MODULE.bazel`, then refresh the lockfile.
`check_build.py --dev` detects mismatched checkout revisions without modifying
them and warns about local changes. Local overrides are for development.
`vcs import` can change existing dependency checkouts; inspect their status
before importing. A downstream application's root module must
also select this Core revision or a newer compatible release: Bzlmod overrides
in dependency modules are not inherited.

This project uses Bazel 8.8.1. Core and Msgs are pinned to Git commits; the
Core pin is needed until a registry release provides the new runtime contract.
Core's transitive
Fast-CDR/Fast-DDS modules use the patched WheelOS registry versions.
PCL `1.15.1.bcr.4` includes the BCR Eigen allocator-detection correction.
Do not override Eigen alignment only for FAST-LIO2: it must share the
dependency graph's allocator configuration with PCL.
Installed runtimes require Python 3.10 and the platform C++ runtime, including
`libgomp1` for OpenMP on Ubuntu 22.04.
When using tools or components from another runtime, coordinate the common
`conf/cyber.pb.conf` explicitly: cross-process transport and SHM notifier must
agree, along with domain, network, clock and message schemas. Include the common
configuration in each runtime; product defaults are not automatically merged.

### 2. Inspect the record and sensor configuration

```bash
source bazel-bin/fast_lio2_runtime/bin/setup.bash
cyber_recorder info /absolute/path/to/input.record.00000
mkdir -p data/conf/fast_lio2 artifacts/record-map
cp "$WHEELOS_RUNTIME_ROOT/conf/fast_lio2/fast_lio2.pb.txt" data/conf/fast_lio2/fast_lio2.pb.txt
cp "$WHEELOS_RUNTIME_ROOT/dag/fast_lio2/fast_lio2.dag" data/fast_lio2.dag
```

For an installed package, source `/opt/wheelos/fast_lio2/bin/setup.bash`
instead. Edit `data/conf/fast_lio2/fast_lio2.pb.txt`:

| Setting | Requirement |
| --- | --- |
| `pointcloud_topic`, `imu_topic`, `imu_message_type` | Must match the record channels and message types. |
| `timestamp_mode: MESSAGE_TIME` | LiDAR and IMU must use a verified acquisition-time basis. Do not substitute receive time. |
| `initial_rotation_lidar_to_imu_*` | Complete quaternion; `qw = 1` represents identity rotation. |
| `initial_translation_lidar_to_imu_*` | Metres, using `p_imu = R_li * p_lidar + t_li`. |
| `extrinsic_est_en` | `true` estimates from the initial extrinsic; `false` keeps it fixed. Neither option validates calibration. |
| `publish_map` | Set to `true` to publish the `/map` topic; the default is `false`. |

Coordinates are metres, angular velocity is rad/s and acceleration is m/s².
The packaged configuration deliberately omits all seven extrinsic values and
the component refuses to start until they are explicitly configured. Add
`initial_rotation_lidar_to_imu_qx`, `_qy`, `_qz`, `_qw` and
`initial_translation_lidar_to_imu_x`, `_y`, `_z` using the full field names
and verified sensor values. Do not replay with unknown clock, unit or frame
semantics. See the
[sensor contract](docs/sensors/fast_lio2_sensor_contract.md).
In `data/fast_lio2.dag`, replace `config_file_path` with the absolute path to
`data/conf/fast_lio2/fast_lio2.pb.txt`. The installed runtime is not modified.

### 3. Record and replay

Open three terminals and source the environment in each:

```bash
source bazel-bin/fast_lio2_runtime/bin/setup.bash
```

For an installed package, source `/opt/wheelos/fast_lio2/bin/setup.bash`
in each terminal instead.

Terminal 1: record the mapping outputs.

```bash
cyber_recorder record -o artifacts/record-map/mapping.record \
  -c /apollo/localization/fast_lio2/pose \
  -c /apollo/localization/fast_lio2/odometry \
  -c /apollo/localization/fast_lio2/metrics \
  -c /apollo/localization/fast_lio2/cloud_registered \
  -c /apollo/localization/fast_lio2/map
```

Terminal 2: start FAST-LIO2.

```bash
mainboard -d "$PWD/data/fast_lio2.dag"
```

Wait for:

```text
FAST-LIO2 component started.
```

Terminal 3: confirm recorder subscriptions, then replay.

```bash
cyber_recorder play -f /absolute/path/to/input.record.00000 -r 0.25
```

Pass segmented input files in chronological order to `-f`.
After playback ends, let processing drain, stop the component, then stop the
output recorder.

## Results

Output segments are under `artifacts/record-map/mapping.record.*`.
Inspect every segment, not only `.00000`:

```bash
cyber_recorder info artifacts/record-map/mapping.record.00000
```

| Topic suffix | Output |
| --- | --- |
| `/pose`, `/odometry` | Scan-matched pose and odometry. |
| `/cloud_registered` | Scans already transformed into the map frame. |
| `/map` | When enabled, periodic local ikd-tree snapshots, not a complete map. |
| `/metrics` | Processed/matched counts, drops, residual, latency and extrinsic estimate. |

A complete map requires combining all registered scans.
PCD, trajectory and preview export is an offline step:

```bash
source bazel-bin/fast_lio2_runtime/bin/setup.bash
python3 tools/inspect_mapping.py \
  --records artifacts/record-map \
  --schemas bazel-bin/tests/runtime_replay_schema.pb \
  --outdir artifacts/record-map/report \
  --video
```

Add `--max-range 20` for indoor recordings with glass facades or distant
outliers, and use `--slice-band Z_MIN Z_MAX` to adjust the time-colored
horizontal slice relative to median pose height.

Keep private records and sensor profiles under `data/` and generated output
under `artifacts/`. Successful replay verifies runtime connectivity, not map
accuracy or extrinsic calibration.

## Development validation

```bash
tools/bazelw test --config=dev \
  --test_env=LD_LIBRARY_PATH= \
  //tests:runtime_archive_test \
  //modules/fast_lio2:fast_lio2_runtime_core_test \
  //modules/fast_lio2:pointcloud_view_adapter_test \
  //modules/fast_lio2:vanjee_imu_adapter_test \
  //modules/fast_lio2:raw_imu_adapter_test \
  //modules/fast_lio2:corrected_imu_adapter_test

cmake -S . -B build && cmake --build build -j2
ctest --test-dir build --output-on-failure
```

`tests/runtime_replay_test.py` exercises one installed or extracted runtime
using a synthetic stationary room and source-owned protobuf descriptors.
The optional `--combined` mode also loads the Vanjee driver library without
starting hardware. Run it in a private IPC/network environment with the
selected runtime's setup sourced. It is not a real-world map-quality test.
The Core `runtime-products` workflow must be updated to invoke this
single-product interface before it can validate this version.

The [runtime package workflow](.github/workflows/runtime.yml) builds from the
locked release graph, checks installation on minimal Ubuntu and replays the
same deb in a separate container without network access. It retains the
candidate, checksums and logs, not private records or mapping products.

## Packaging

On Ubuntu 22.04 x86_64, build the standalone runtime package with
`python3 tools/check_build.py && tools/bazelw build --config=release //:fast_lio2_deb`.
This uses the pinned Git sources and lockfile, not local `pkgs/` overrides.
Install with `sudo apt install "$PWD/bazel-bin/fast_lio2_deb.deb"` and source
`/opt/wheelos/fast_lio2/bin/setup.bash`. It contains Core tools
and libraries as well as the component. For a product with sensor drivers,
prefer assembling their `runtime_module` targets and FAST-LIO2 in one
`runtime_product`, then archive and package that product. Each product owns
its shared `conf/cyber.pb.conf`.

`VERSION` controls the deb and CMake versions; keep the Bzlmod version in
`MODULE.bazel` equal. A `v<VERSION>` tag runs the candidate checks and
stages the tested bytes as a draft GitHub Release. Configure required
reviewers and tag restrictions on GitHub's `release` environment. Review
the draft and publish it manually without rebuilding. The package includes
the project and vendored IKFoM/ikd-tree license texts; review the complete
transitive third-party notices before public distribution.

After a release is published, a user with GitHub CLI access can download and
verify its assets before installation:

```bash
version=0.1.0  # Select the desired published version.
gh release download "v$version" --dir artifacts/release
(cd artifacts/release && sha256sum --check SHA256SUMS)
sudo apt install "$PWD/artifacts/release/wheelos-fast-lio2_${version}_amd64.deb"
source /opt/wheelos/fast_lio2/bin/setup.bash
```

Reference documentation:

- [Documentation index](docs/README.md)
- [Runtime architecture](docs/architecture/fast_lio2_runtime_architecture.md)
- [Algorithm contract](docs/algorithm/fast_lio2_algorithm_invariants.md)
- [Sensor contract](docs/sensors/fast_lio2_sensor_contract.md)
