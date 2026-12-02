#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
SUITE_DIR="$(cd -- "${SCRIPT_DIR}/.." && pwd)"
CONTAINER_NAME="go2-mapping"
IMAGE_NAME="${GO2_NAV_IMAGE:-go2-project-nav:local}"
DISPLAY_VALUE="${DISPLAY:-:0}"
XAUTH_FILE="${XAUTHORITY:-${HOME}/.Xauthority}"

if [[ ! -f "${XAUTH_FILE}" && -f "/run/user/$(id -u)/gdm/Xauthority" ]]; then
  XAUTH_FILE="/run/user/$(id -u)/gdm/Xauthority"
fi

if [[ ! -f "${XAUTH_FILE}" ]]; then
  echo "找不到 Xauthority：${XAUTH_FILE}" >&2
  exit 1
fi

# These containers contain either an incompatible fixed map->odom transform or
# an earlier scan preflight. Mapping owns this TF tree while it runs.
docker rm -f go2-model-visualization go2-slam-preflight \
  go2-navigation-preflight "${CONTAINER_NAME}" \
  >/dev/null 2>&1 || true

docker run -d \
  --name "${CONTAINER_NAME}" \
  --network host \
  -e DISPLAY="${DISPLAY_VALUE}" \
  -e XAUTHORITY=/tmp/Xauthority \
  -v "${XAUTH_FILE}:/tmp/Xauthority:ro" \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v "${SUITE_DIR}/config/cyclonedds.xml:/work/cyclonedds.xml:ro" \
  -v "${SUITE_DIR}/config/go2_slam_toolbox.yaml:/work/go2_slam_toolbox.yaml:ro" \
  -v "${SUITE_DIR}/config/go2_mapping.rviz:/work/go2_mapping.rviz:ro" \
  -v "${SUITE_DIR}/scripts/go2_sensor_time_bridge.py:/work/go2_sensor_time_bridge.py:ro" \
  -v "${SUITE_DIR}/scripts/go2_accumulated_scan.py:/work/go2_accumulated_scan.py:ro" \
  -v "${SUITE_DIR}/maps:/work/maps:rw" \
  -v "${SUITE_DIR}/logs:/work/logs:rw" \
  "${IMAGE_NAME}" \
  bash -lc '
    set -eo pipefail
    source /opt/ros/humble/setup.bash
    source /unitree_ws/install/setup.bash
    source /go2_project_ws/install/setup.bash
    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    export CYCLONEDDS_URI=file:///work/cyclonedds.xml
    trap "kill 0" EXIT INT TERM

    python3 /work/go2_sensor_time_bridge.py > /work/logs/go2-mapping-time-bridge.log 2>&1 &
    ros2 run tf2_ros static_transform_publisher \
      --x 0.001832 --y 0.000108 --z 0.253633 \
      --roll 0 --pitch 0 --yaw 0 \
      --frame-id base_link --child-frame-id utlidar_lidar \
      > /work/logs/go2-mapping-lidar-tf.log 2>&1 &
    python3 /work/go2_accumulated_scan.py \
      --ros-args \
      -p accumulation_time:=0.8 \
      -p min_height:=-0.20 -p max_height:=1.50 \
      -p range_min:=0.45 -p range_max:=15.0 \
      > /work/logs/go2-mapping-scan.log 2>&1 &
    ros2 launch slam_toolbox online_async_launch.py \
      slam_params_file:=/work/go2_slam_toolbox.yaml use_sim_time:=false \
      > /work/logs/go2-mapping-slam.log 2>&1 &
    sleep 4
    rviz2 -d /work/go2_mapping.rviz \
      > /work/logs/go2-mapping-rviz.log 2>&1 &
    wait -n
  '

echo "已启动 ${CONTAINER_NAME}：点云转换、里程计 TF、SLAM Toolbox 和 RViz。"
echo "运动控制仍未连接；保存地图请运行 ./scripts/save_go2_map.sh <名称>"
