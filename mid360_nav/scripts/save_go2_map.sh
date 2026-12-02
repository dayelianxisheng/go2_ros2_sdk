#!/usr/bin/env bash
set -euo pipefail

MAP_NAME="${1:-go2_map_$(date +%Y%m%d_%H%M%S)}"
if [[ ! "${MAP_NAME}" =~ ^[A-Za-z0-9_-]+$ ]]; then
  echo "地图名只允许字母、数字、下划线和连字符。" >&2
  exit 2
fi

docker exec -e MAP_NAME="${MAP_NAME}" go2-mapping bash -lc '
  set -eo pipefail
  source /opt/ros/humble/setup.bash
  source /unitree_ws/install/setup.bash
  source /go2_project_ws/install/setup.bash
  export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
  export CYCLONEDDS_URI=file:///work/cyclonedds.xml
  ros2 run nav2_map_server map_saver_cli \
    -f "/work/maps/${MAP_NAME}" --ros-args -p save_map_timeout:=10.0
  ros2 service call /slam_toolbox/serialize_map \
    slam_toolbox/srv/SerializePoseGraph \
    "{filename: /work/maps/${MAP_NAME}}"
'

echo "已保存 maps/${MAP_NAME}.pgm、.yaml 以及 SLAM 位姿图文件。"
