# Go2 EDU + MID-360 标准启动流程

## 1. 上电前

- Go2、MID-360、开发电脑网线连接完成。
- 遥控器在手，现场无人员和障碍物。
- 不启动其他 Go2 WebRTC 客户端。

## 2. 进入工程

```bash
cd /home/zq/Documents/ChatGPT/机器人/go2_ws/src/go2_ros2_sdk
```

## 3. 运行前检查

Go2 和雷达上电后执行：

```bash
./go2.sh doctor
```

只有输出 `READY` 才进入任务。

## 4A. 建图

```bash
./go2.sh mapping
./go2.sh status
```

用官方遥控器驱动 Go2 完成场地覆盖，然后保存：

```bash
./go2.sh save office_01
./go2.sh stop
```

## 4B. 导航

使用已验证的默认地图：

```bash
./go2.sh navigation
```

RViz 中按顺序操作：

1. `2D Pose Estimate`：设定机器人实际位姿。
2. 确认雷达扫描与地图墙体重合。
3. 返回终端执行 `./go2.sh status`。
4. `Nav2 Goal`：首次只发送 2—3 m 的空旷路线。

使用其他地图：

```bash
./go2.sh navigation office_01
```

## 5. 结束

```bash
./go2.sh stop
```

排障时才使用：

```bash
./go2.sh logs driver
./go2.sh logs nav
./go2.sh logs slam
./go2.sh shell
```
