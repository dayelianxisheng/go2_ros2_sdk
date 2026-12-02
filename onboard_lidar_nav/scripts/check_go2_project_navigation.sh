#!/usr/bin/env bash
set -euo pipefail

CONTAINER_NAME="go2-project-navigation"
SUITE_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"

if [[ "$(docker inspect -f '{{.State.Running}}' "${CONTAINER_NAME}" 2>/dev/null || true)" != "true" ]]; then
  echo "导航容器 ${CONTAINER_NAME} 未运行。" >&2
  exit 1
fi

if ! grep -q 'Robot 0 validated and ready' "${SUITE_DIR}/logs/go2-project-driver.log"; then
  echo "Go2 WebRTC 尚未完成验证。" >&2
  tail -n 20 "${SUITE_DIR}/logs/go2-project-driver.log" >&2
  exit 2
fi

docker exec "${CONTAINER_NAME}" bash -lc '
  set -eo pipefail
  source /opt/ros/humble/setup.bash
  source /unitree_ws/install/setup.bash
  source /go2_project_ws/install/setup.bash
  export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
  export CYCLONEDDS_URI=file:///work/cyclonedds.xml

  nodes="map_server amcl controller_server smoother_server planner_server behavior_server bt_navigator waypoint_follower velocity_smoother"
  for node in ${nodes}; do
    state="$(timeout 3 ros2 lifecycle get "/${node}" 2>/dev/null || true)"
    if [[ "${state}" != *"active [3]"* ]]; then
      echo "FAIL /${node}: ${state:-无响应}" >&2
      exit 3
    fi
  done

  if ! ros2 node list 2>/dev/null | grep -qx "/robot_state_publisher"; then
    echo "FAIL robot_state_publisher 未运行。" >&2
    exit 4
  fi

  tf_output="$(timeout 2 ros2 run tf2_ros tf2_echo map base_link 2>/dev/null || true)"
  if [[ "${tf_output}" != *"Translation:"* ]]; then
    echo "FAIL map -> base_link 不可用；请在 RViz 重新执行 2D Pose Estimate。" >&2
    exit 5
  fi

  model_tf="$(timeout 2 ros2 run tf2_ros tf2_echo base_link FR_foot 2>/dev/null || true)"
  if [[ "${model_tf}" != *"Translation:"* ]]; then
    echo "FAIL 机器人关节模型 TF 不可用。" >&2
    exit 6
  fi

  action_info="$(ros2 action info /navigate_to_pose 2>/dev/null)"
  if [[ "${action_info}" != *"Action servers: 1"* ]]; then
    echo "FAIL /navigate_to_pose 没有动作服务器。" >&2
    exit 7
  fi

  cmd_info="$(ros2 topic info /cmd_vel_out -v 2>/dev/null)"
  if [[ "${cmd_info}" != *"Node name: twist_mux"* || "${cmd_info}" != *"Node name: go2_driver_node"* ]]; then
    echo "FAIL cmd_vel_out 未连通 twist_mux 与 go2_driver_node。" >&2
    exit 8
  fi

  scan_info="$(ros2 topic info /scan -v 2>/dev/null)"
  if [[ "${scan_info}" != *"Node name: go2_accumulated_scan"* ]]; then
    echo "FAIL /scan 不是 Go2 内置雷达累积扫描。" >&2
    exit 9
  fi

  echo "PASS：Nav2、定位、机器人模型 TF、内置雷达累积扫描和控制链均已连通。"

  goal_status="$(timeout 3 ros2 topic echo \
    /navigate_to_pose/_action/status --once 2>/dev/null \
    | grep "^  status:" | tail -n 1 | cut -d: -f2 | tr -d " " || true)"
  case "${goal_status}" in
    1) goal_label="ACCEPTED（已接收）" ;;
    2) goal_label="EXECUTING（执行中）" ;;
    3) goal_label="CANCELING（取消中）" ;;
    4) goal_label="SUCCEEDED（已成功）" ;;
    5) goal_label="CANCELED（已取消）" ;;
    6) goal_label="ABORTED（已中止）" ;;
    *) goal_label="NONE（尚未发送目标）" ;;
  esac
  echo "NAVIGATION_LAST_GOAL=${goal_label}"
'

echo "PASS：Go2 WebRTC 已连接；本检查没有发送导航目标或运动命令。"
