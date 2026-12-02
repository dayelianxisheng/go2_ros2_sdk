# Go2 EDU + MID-360 专业启动流程

## 建图

```bash
cd /home/zq/Documents/ChatGPT/机器人/go2_ws/src/go2_ros2_sdk
./go2.sh mid360 stop
./go2.sh mid360 doctor
./go2.sh mid360 mapping
./go2.sh mid360 status
```

在 RViz 中确认 `/go2/livox/lidar` 点云、`/scan` 和机器人朝向一致。用官方遥控器
完成场地覆盖和闭环，然后保存：

```bash
./go2.sh mid360 save mid360_map
./go2.sh mid360 stop
```

## 导航

```bash
./go2.sh mid360 navigation mid360_map.yaml
./go2.sh mid360 status
```

在 RViz 中使用一次 **2D Pose Estimate** 对齐实际位姿，确认 `/scan` 与地图墙体
重合后再发送 **Nav2 Goal**。

## 数据判据

- MID-360 地址：`192.168.123.20`
- 扩展计算机：`192.168.123.18`
- 真正的 MID-360 点云：`/livox/lidar`
- 驱动输出：约 `10 Hz`、约 `20,000` 点/帧
- `/utlidar/*`：Go2 原厂雷达和里程计话题，不是 MID-360 点云

雷达发热只表示保持供电。是否接入 ROS 以 `./go2.sh mid360 doctor` 的结果为准。
