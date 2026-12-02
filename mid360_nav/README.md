# Go2 EDU + Livox MID-360 mapping and navigation

This profile uses the add-on MID-360 shown on the robot's expansion mount. It
does not use `/utlidar/cloud_base` as point-cloud input.

## Verified data path

```text
MID-360 192.168.123.20
  -> official livox_ros_driver2 1.2.6 on expansion PC 192.168.123.18
  -> /livox/lidar (sensor_msgs/msg/PointCloud2, about 10 Hz, about 20k points/frame)
  -> local receipt-time bridge: /go2/livox/lidar
  -> sensor-to-base_link transform + Go2 /utlidar/robot_odom
  -> odometry-compensated /scan
  -> SLAM Toolbox or AMCL/Nav2
```

The expansion computer already contains the driver workspace and device config:

```text
/home/unitree/go2-fire-inspection-runtime/livox_ws_13eb05e
/home/unitree/go2-fire-inspection-runtime/config/MID360_onboard_192.168.123.18.json
```

The profile starts this existing driver in standard PointCloud2 mode. The
expansion computer has a persistent 16 MiB UDP receive-buffer setting in
`/etc/sysctl.d/90-livox-rmem.conf`, which CycloneDDS needs for this data rate.

## Commands

```bash
cd /home/zq/Documents/ChatGPT/机器人/go2_ws/src/go2_ros2_sdk

./go2.sh mid360 doctor
./go2.sh mid360 mapping
./go2.sh mid360 status
./go2.sh mid360 save mid360_map
./go2.sh mid360 stop

./go2.sh mid360 navigation mid360_map.yaml
```

`mapping` and `navigation` automatically start the remote Livox driver over
SSH. `stop` also stops it. The workstation SSH key is installed for the
`unitree` account on this robot, so routine startup does not require a password.

## Extrinsic calibration

The checked-in initial transform is:

```text
base_link -> livox_frame
x=0.12 m, y=0.00 m, z=0.34 m, roll=pitch=yaw=0
```

It is an initial estimate from the physical mount and stationary point-cloud
geometry. Before precision mapping, measure or calibrate all six values. They
can be overridden without editing files:

```bash
MID360_X=0.12 MID360_Y=0.00 MID360_Z=0.34 \
MID360_ROLL=0 MID360_PITCH=0 MID360_YAW=0 \
./go2.sh mid360 mapping
```

Adjust roll and pitch until the floor is level, then adjust yaw until walls in
`/scan` align with the robot's forward axis. The map must be rebuilt after the
extrinsic changes.
