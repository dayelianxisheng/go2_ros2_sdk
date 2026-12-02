# Go2 EDU 内置雷达启动流程

## 建图

```bash
cd /home/zq/Documents/ChatGPT/机器人/go2_ws/src/go2_ros2_sdk
./go2.sh onboard stop
./go2.sh onboard doctor
./go2.sh onboard mapping
```

用官方遥控器低速探索并完成闭环。保存地图：

```bash
./go2.sh onboard save onboard_map
./go2.sh onboard stop
```

## 导航

```bash
./go2.sh onboard navigation onboard_map.yaml
./go2.sh onboard status
```

在 RViz 用 **2D Pose Estimate** 校准一次实际位姿，再用 **Nav2 Goal** 发送目标。

## MID-360

当前仅检查 MID-360 硬件和驱动状态：

```bash
./go2.sh mid360 doctor
```

MID-360 雷达是 `192.168.123.20`，扩展计算机是
`192.168.123.18`。驱动启动后话题应为 `/livox/lidar` 和
`/livox/imu`。当前内置雷达流程不订阅它们。
