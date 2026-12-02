# Go2 EDU + Livox MID-360 mapping and navigation

For daily operation, use the repository entry point and the short field
procedure in [`STARTUP.md`](STARTUP.md):

```bash
cd /home/zq/Documents/ChatGPT/机器人/go2_ws/src/go2_ros2_sdk
./go2.sh doctor
./go2.sh mapping       # or: ./go2.sh navigation
./go2.sh status
./go2.sh stop
```

The commands below document the underlying scripts and configuration.

This directory contains the real-robot mapping and navigation setup validated on
a Unitree Go2 EDU fitted with a Livox MID-360. It keeps the repository's WebRTC
driver for motion control and uses the robot's Ethernet DDS topics for LiDAR and
odometry.

## Data flow

```text
/utlidar/cloud_base + /utlidar/robot_odom
  -> timestamp/odometry bridge
  -> motion-compensated 0.8 s point-cloud accumulation
  -> /scan
  -> SLAM Toolbox or AMCL/Nav2
  -> /cmd_vel -> twist_mux -> go2_driver_node -> WebRTC Sport API
```

The bridge rebases the first odometry sample to the local origin and replaces
the robot sensor timestamps with the workstation receive time. The accumulated
scan compensates each cloud frame with odometry before projecting it into 720
LaserScan bins.

## Requirements

- Unitree Go2 EDU and Livox MID-360
- Ubuntu 22.04 with Docker and X11 access
- Wired robot network; the tested robot address is `192.168.123.161`
- ROS topics `/utlidar/cloud_base` and `/utlidar/robot_odom`

Edit the network interface in `config/cyclonedds.xml` before starting. The
checked-in value is `enp5s0`, which was the interface used during validation.

The tested workstation already uses `go2-edu-dev:prepared` (the ROS 2 Humble +
Unitree DDS base) and the local project image `go2-project-nav:local`. If the
project image exists, no image build is required:

```bash
docker image inspect go2-project-nav:local
```

After changing the SDK source, rebuild that image from the repository root. The
small rebuild layer uses the existing `go2-edu-dev:prepared` base image:

```bash
git submodule update --init --recursive
docker build -t go2-project-nav:local \
  -f docker/Dockerfile.mid360-nav .
```

The scripts use `go2-project-nav:local` by default. Override it with
`GO2_NAV_IMAGE` if a different image tag is required.

## Mapping

From this directory:

```bash
./scripts/start_go2_mapping.sh
```

Drive the robot with the official remote control. Cover the outer boundary and
main passages first, revisit previously mapped areas for loop closure, and save
the result with:

```bash
./scripts/save_go2_map.sh office_mid360
```

The map image, YAML and SLAM Toolbox pose graph are written to `maps/`. Site maps
are intentionally ignored by Git.

## Navigation

Start navigation with an explicit map YAML path:

```bash
ROBOT_IP=192.168.123.161 \
  ./scripts/start_go2_project_navigation.sh maps/office_mid360.yaml
```

Check the complete chain without sending a movement command:

```bash
./scripts/check_go2_project_navigation.sh
```

In RViz, set the actual robot pose once with **2D Pose Estimate**, verify that
the scan aligns with the map, and then send a target with **Nav2 Goal**.

Restart RViz without losing the AMCL state:

```bash
./scripts/restart_go2_project_rviz.sh
```

Stop the mapping/navigation containers:

```bash
./scripts/stop_go2_apps.sh
```

## Validated parameters

| Parameter | Value |
|---|---:|
| Point-cloud accumulation | 0.8 s |
| Height filter | -0.20 to 1.50 m |
| Range filter | 0.45 to 15.0 m |
| Nav2 maximum linear velocity | 0.50 m/s |
| Nav2 maximum angular velocity | 1.00 rad/s |
| Linear acceleration limit | 2.50 m/s² |
| Angular acceleration limit | 3.20 rad/s² |
| Controller frequency | 3 Hz |
| Velocity smoother frequency | 20 Hz |

The navigation URDF deliberately omits fixed `map -> odom -> base_link`
transforms. AMCL owns `map -> odom`, while the odometry bridge owns
`odom -> base_link`.

Keep the official remote control ready during real-robot testing. Confirm that
the robot is unlocked, standing, and surrounded by free space before sending a
Nav2 goal.
