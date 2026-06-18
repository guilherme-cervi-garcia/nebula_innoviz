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

## Package Structure

```
nebula_innoviz/
├── nebula_innoviz/                    # ROS2 composable node (Nebula ROS wrapper)
│   ├── include/nebula_innoviz/
│   │   └── innoviz_ros_wrapper.hpp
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
│   │   └── innoviz_common.hpp
│   ├── CMakeLists.txt
│   └── package.xml
└── README.md
```

## Dependencies

- ROS2 Humble
- InnovizAPI v5.6.2 (shared libraries at `nebula_innoviz/lib/linux_x86/`)
- `nebula_core_common` (point types, utilities)
- `nebula_core_ros` (ROS2 utilities, diagnostics)

## Network Privileges

The InnovizAPI uses `libpcap` internally to capture raw UDP packets, which requires
`CAP_NET_RAW`. This capability is granted to the node binary after each build:

```bash
sudo setcap cap_net_raw,cap_net_admin=eip <path_to_binary>
```

`setcap` strips `LD_LIBRARY_PATH`, so all required libraries must be registered via
`/etc/ld.so.conf.d/` instead. See the `innoviz_ros2` development report for details.

## Build

```bash
cd ~/autoware/workspace
colcon build --packages-up-to nebula_innoviz
```

After each build, reapply `setcap`:

```bash
sudo setcap cap_net_raw,cap_net_admin=eip \
  install/nebula_innoviz/lib/nebula_innoviz/innoviz_ros_wrapper
```

## Launch

> **Note:** Topic name and TF frame ID depend on the Autoware sensor kit configuration on the
> target vehicle. See Open Questions below.

```bash
ros2 launch nebula_innoviz nebula_innoviz.launch.xml \
  sensor_ip:=192.168.0.3 \
  host_ip:=192.168.0.2 \
  frame_id:=<TBD>
```

## Sensor Setup

Before launching, configure the InnovizOne web interface at `http://192.168.0.3`:

- Set **UDP Destination IPv4** to `192.168.0.2` under Network Configuration
- The web interface requires Chrome or Firefox; restart the sensor if HTTP 500 errors occur

## Point Cloud Output

The driver publishes on `/points` (topic name subject to change — see OQ1) with type
`sensor_msgs/PointCloud2` using the `NebulaPoint` (`PointXYZIRCAEDT`) layout:

| Field       | Value                                      |
|-------------|--------------------------------------------|
| x, y, z     | From InnovizAPI (meters)                   |
| intensity   | Reflectivity from InnovizAPI               |
| return_type | Mapped from reflection index (0→STRONGEST, 1→LAST, 2→FIRST) |
| channel     | 0 (solid-state, no scan channels)          |
| azimuth     | Computed from x, y                         |
| elevation   | Computed from x, y, z                      |
| distance    | Computed from x, y, z                      |
| timestamp   | 0 (all points captured simultaneously)     |

## Open Questions

| # | Question |
|---|----------|
| OQ1 | What topic name/namespace does Autoware on the M8 expect for LiDAR input? |
| OQ2 | What TF frame ID is expected for the InnovizOne on the M8? |
| OQ3 | Which reflection output(s) should be converted and published — one or multiple? |

## Related

- `innoviz_ros2` — standalone ROS2 driver (basis for this package)
- [Nebula integration guide](https://tier4.github.io/nebula/integration_guide/)
- [InnovizAPI](https://github.com/InnovizTechnologies/InnovizAPI)
- [Autoware Universe](https://github.com/autowarefoundation/autoware_universe)
