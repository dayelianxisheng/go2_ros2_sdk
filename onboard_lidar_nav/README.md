# Go2 EDU built-in LiDAR mapping and navigation

This is the default real-robot profile. It consumes the Go2 DDS topics
`/utlidar/*`. The MID-360 expansion computer may remain online because its
official driver uses the separate `/livox/*` namespace, which this profile does
not subscribe to.

## Sensor path

```text
Go2 built-in LiDAR
  -> /utlidar/cloud_base (base_link, about 15 Hz)
  -> /utlidar/robot_odom (about 150 Hz)
  -> local-time bridge
  -> odometry-compensated /scan
  -> SLAM Toolbox or AMCL/Nav2
```

Navigation commands use the repository's existing control path:

```text
Nav2 -> twist_mux -> go2_driver_node -> WebRTC Sport API -> Go2
```

## Commands

```bash
cd /home/zq/Documents/ChatGPT/机器人/go2_ws/src/go2_ros2_sdk

./go2.sh onboard doctor
./go2.sh onboard mapping
./go2.sh onboard save onboard_map
./go2.sh onboard navigation onboard_map.yaml
./go2.sh onboard status
./go2.sh onboard stop
```

Hardware addresses verified on this robot:

- Go2 expansion computer: `192.168.123.18`
- add-on Livox MID-360: `192.168.123.20`
- Go2 body/WebRTC endpoint: `192.168.123.161`

`./go2.sh mid360 doctor` checks the separate Livox hardware and driver state.
MID-360 SLAM/Nav2 startup is intentionally blocked until `/livox/lidar` is
converted and calibrated for this navigation stack.
