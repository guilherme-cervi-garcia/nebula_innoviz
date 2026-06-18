# nebula_innoviz

ROS2 driver for the InnovizOne solid-state LiDAR, integrated into the
[Nebula](https://github.com/tier4/nebula) sensor driver framework for use with
[Autoware Universe](https://github.com/autowarefoundation/autoware_universe).

## Overview

This package wraps the InnovizOne LiDAR driver into a Nebula-compatible composable node,
publishing point clouds in the `NebulaPoint` (`PointXYZIRCAEDT`) format expected by Autoware's
perception pipeline.

The InnovizOne communicates via a proprietary SDK (InnovizAPI v5.6.2), which handles UDP
communication and frame decoding internally. For this reason, the standard Nebula sub-packages
`nebula_innoviz_decoders` and `nebula_innoviz_hw_interfaces` are omitted — their responsibilities
are fulfilled by the InnovizAPI. Only the `common` and ROS wrapper packages are provided.

Packet-level recording and offline replay (`launch_hw:=false`) are **not supported** because
the InnovizAPI intercepts the UDP layer internally and provides no access to raw packets.
Point cloud recording should be done by recording the `/points` topic directly via rosbag2.

## Package Structure

```
nebula_innoviz/
├── nebula_innoviz/                    # ROS2 composable node (Nebula ROS wrapper)
│   ├── include/nebula_innoviz/
│   │   └── innoviz_ros_wrapper.hpp
│   ├── innoviz_api/                   # InnovizAPI v5.6.2 (proprietary SDK)
│   │   ├── include/
│   │   └── lib/linux_x86/
│   ├── src/
│   │   └── innoviz_ros_wrapper.cpp
│   ├── launch/
│   │   └── nebula_innoviz.launch.xml
│   ├── config/
│   │   └── innoviz_one.param.yaml
│   ├── CMakeLists.txt
│   └── package.xml
├── nebula_innoviz_common/             # Sensor configuration types (no ROS dependency)
│   ├── include/nebula_innoviz_common/
│   │   ├── innoviz_calibration_data.hpp
│   │   └── innoviz_configuration.hpp
│   ├── CHANGELOG.rst
│   ├── CMakeLists.txt
│   └── package.xml
├── run.sh                             # Build, configure, and launch script
└── README.md
```

## Dependencies

- ROS2 Humble
- InnovizAPI v5.6.2 (bundled at `nebula_innoviz/innoviz_api/`)
- `nebula_core_common` (point types, utilities)
- `nebula_core_ros` (ROS2 utilities, diagnostics)

## Network Privileges

The InnovizAPI uses `libpcap` internally to capture raw UDP packets, which requires
`CAP_NET_RAW`. Since `nebula_innoviz` runs as a composable node inside a
`component_container`, the capability must be applied to the container binary:

```bash
sudo setcap cap_net_raw,cap_net_admin=eip \
  /opt/ros/humble/lib/rclcpp_components/component_container
```

`setcap` strips `LD_LIBRARY_PATH`, so all required libraries must be registered via
`/etc/ld.so.conf.d/`:

```bash
# InnovizAPI libraries
echo "<path_to_nebula_innoviz>/nebula_innoviz/innoviz_api/lib/linux_x86" | \
  sudo tee /etc/ld.so.conf.d/nebula_innoviz.conf

# nebula_core_ros (built locally, not in /opt/ros/humble)
echo "<workspace>/install/nebula_core_ros/lib" | \
  sudo tee /etc/ld.so.conf.d/nebula_core_ros.conf

sudo ldconfig
```

All of the above is handled automatically by `run.sh`.

## Quick Start

The recommended way to build and launch is via `run.sh`, which handles library
registration, sensor detection, build, `setcap`, and launch:

```bash
cd ~/autoware/workspace/nebula_innoviz
./run.sh
```

The script will:
1. Register library paths via `ldconfig`
2. Detect the sensor on the Ethernet interface (tries all `e*` interfaces)
3. Build `nebula_innoviz`
4. Apply `CAP_NET_RAW` to `component_container`
5. Wait 15 seconds for the sensor to be ready
6. Launch the driver

## Manual Build and Launch

```bash
cd ~/autoware/workspace
colcon build --packages-select nebula_innoviz \
  --packages-ignore nebula_core_common nebula_core_decoders nebula_core_ros nebula_innoviz_common

sudo setcap cap_net_raw,cap_net_admin=eip \
  /opt/ros/humble/lib/rclcpp_components/component_container

source install/setup.bash
ros2 launch nebula_innoviz nebula_innoviz.launch.xml
```

## Sensor Setup

Before launching, configure the InnovizOne web interface at `http://192.168.0.3`:

- Set **UDP Destination IPv4** to `192.168.0.2` under Network Configuration
- The web interface requires Chrome or Firefox; restart the sensor if HTTP 500 errors occur

## Published Topics

| Topic | Type | Description |
|-------|------|-------------|
| `/points` | `PointCloud2` (`PointXYZIRCAEDT`) | Primary output — reflection selected by `return_mode` |
| `points_reflection_0` | `PointCloud2` | First reflection (strongest) |
| `points_reflection_1` | `PointCloud2` | Second reflection (last) |
| `points_reflection_2` | `PointCloud2` | Third reflection (first) |
| `points_summation` | `PointCloud2` | Summation reflection |
| `debug/decode_duration_ms` | `Float64` | Decode time per frame |
| `debug/publish_duration_ms` | `Float64` | Publish time per frame |

All topics are published lazily — conversion only occurs when a subscriber is present,
enabling efficient use inside a ROS2 component container.

## Point Cloud Format

| Field | Value |
|-------|-------|
| x, y, z | From InnovizAPI (meters, converted from cm) |
| intensity | Reflectivity from InnovizAPI |
| return_type | Mapped from reflection index (0→STRONGEST, 1→LAST, 2→FIRST, 3→UNKNOWN) |
| channel | 0 (solid-state, no scan channels) |
| azimuth | Computed from x, y (radians) |
| elevation | Computed from x, y, z (radians) |
| distance | Computed from x, y, z (meters) |
| timestamp | 0 (all points captured simultaneously) |

## Parameters

| Parameter | Default | Description |
|-----------|---------|-------------|
| `connection.sensor_ip` | `192.168.0.3` | InnovizOne IP address |
| `connection.host_ip` | `192.168.0.2` | Host IP address |
| `frame_id` | `base_link` | TF frame for point cloud header |
| `config_file_path` | — | Path to `om_config.json` |
| `timeout_ms` | `1000` | Frame grab timeout (ms) |
| `false_positive_alarm_threshold` | `0.01` | PFA filter threshold |
| `return_mode` | `0` | Primary output (0=REFLECTION_0, 1=REFLECTION_1, 2=REFLECTION_2, 3=SUMMATION) |

## Open Questions

| # | Question |
|---|----------|
| OQ1 | What topic name/namespace does Autoware on the M8 expect for LiDAR input? |
| OQ3 | Which reflection output should be the primary `/points` output on the M8? |

## Related

- `innoviz_ros2` — standalone ROS2 driver (basis for this package)
- [Nebula integration guide](https://tier4.github.io/nebula/integration_guide/)
- [InnovizAPI](https://github.com/InnovizTechnologies/InnovizAPI)
- [Autoware Universe](https://github.com/autowarefoundation/autoware_universe)
