#!/usr/bin/env bash
set -euo pipefail

CONTAINER_NAME="go2-project-navigation"

if [[ "$(docker inspect -f '{{.State.Running}}' "${CONTAINER_NAME}" 2>/dev/null || true)" != "true" ]]; then
  echo "导航容器 ${CONTAINER_NAME} 未运行，请先执行 ./scripts/start_go2_project_navigation.sh。" >&2
  exit 1
fi

docker exec "${CONTAINER_NAME}" bash -lc 'pkill -x rviz2 >/dev/null 2>&1 || true'
sleep 1

docker exec -d "${CONTAINER_NAME}" bash -lc '
  source /opt/ros/humble/setup.bash
  source /unitree_ws/install/setup.bash
  source /go2_project_ws/install/setup.bash
  export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
  export CYCLONEDDS_URI=file:///work/cyclonedds.xml
  export LIBGL_ALWAYS_SOFTWARE=1
  exec rviz2 -d /work/go2_project.rviz \
    > /work/logs/go2-project-rviz.log 2>&1
'

sleep 3
if ! docker exec "${CONTAINER_NAME}" pgrep -x rviz2 >/dev/null; then
  echo "RViz 重启失败：" >&2
  docker exec "${CONTAINER_NAME}" tail -n 30 /work/logs/go2-project-rviz.log >&2 || true
  exit 2
fi

echo "RViz 已重新启动；Nav2、WebRTC 和 AMCL 未重启。"
