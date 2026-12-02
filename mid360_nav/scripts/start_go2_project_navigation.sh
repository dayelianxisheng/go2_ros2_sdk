#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
SUITE_DIR="$(cd -- "${SCRIPT_DIR}/.." && pwd)"
PROJECT_DIR="$(cd -- "${SUITE_DIR}/.." && pwd)"
CONTAINER_NAME="go2-project-navigation"
MAP_ARG="${1:-}"
ROBOT_IP_VALUE="${ROBOT_IP:-192.168.123.161}"
IMAGE_NAME="${GO2_NAV_IMAGE:-go2-project-nav:local}"
DISPLAY_VALUE="${DISPLAY:-:0}"
XAUTH_FILE="${XAUTHORITY:-${HOME}/.Xauthority}"
MID360_X="${MID360_X:-0.12}"
MID360_Y="${MID360_Y:-0.0}"
MID360_Z="${MID360_Z:-0.34}"
MID360_ROLL="${MID360_ROLL:-0.0}"
MID360_PITCH="${MID360_PITCH:-0.0}"
MID360_YAW="${MID360_YAW:-0.0}"

"${SCRIPT_DIR}/remote_mid360_driver.sh" start

if [[ -z "${MAP_ARG}" ]]; then
  echo "用法：$0 /path/to/map.yaml" >&2
  exit 2
fi

if [[ ! -f "${XAUTH_FILE}" && -f "/run/user/$(id -u)/gdm/Xauthority" ]]; then
  XAUTH_FILE="/run/user/$(id -u)/gdm/Xauthority"
fi

if [[ ! -f "${MAP_ARG}" ]]; then
  echo "找不到地图 YAML：${MAP_ARG}" >&2
  exit 1
fi
if [[ ! -f "${XAUTH_FILE}" ]]; then
  echo "找不到 Xauthority：${XAUTH_FILE}" >&2
  exit 1
fi

MAP_FILE="$(realpath "${MAP_ARG}")"
MAP_BASENAME="$(basename "${MAP_FILE}")"
MAP_DIR="$(dirname "${MAP_FILE}")"

mkdir -p "${SUITE_DIR}/logs"
rm -f "${SUITE_DIR}/logs/go2-project-driver.log"
: > "${SUITE_DIR}/logs/go2-project-driver.log"

docker rm -f go2-model-visualization go2-slam-preflight go2-mapping \
  go2-navigation-preflight go2-project-driver-test \
  "${CONTAINER_NAME}" >/dev/null 2>&1 || true

docker run -d \
  --name "${CONTAINER_NAME}" \
  --network host \
  -e DISPLAY="${DISPLAY_VALUE}" \
  -e XAUTHORITY=/tmp/Xauthority \
  -e ROBOT_IP="${ROBOT_IP_VALUE}" \
  -e CONN_TYPE=webrtc \
  -e MAP_BASENAME="${MAP_BASENAME}" \
  -e MID360_X="${MID360_X}" -e MID360_Y="${MID360_Y}" -e MID360_Z="${MID360_Z}" \
  -e MID360_ROLL="${MID360_ROLL}" -e MID360_PITCH="${MID360_PITCH}" -e MID360_YAW="${MID360_YAW}" \
  -v "${XAUTH_FILE}:/tmp/Xauthority:ro" \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v "${SUITE_DIR}/config/cyclonedds.xml:/work/cyclonedds.xml:ro" \
  -v "${PROJECT_DIR}/go2_robot_sdk/config/nav2_params.yaml:/work/nav2_params.yaml:ro" \
  -v "${PROJECT_DIR}/go2_robot_sdk/config/twist_mux.yaml:/work/twist_mux.yaml:ro" \
  -v "${PROJECT_DIR}/go2_robot_sdk/config/single_robot_conf.rviz:/work/go2_project.rviz:ro" \
  -v "${SUITE_DIR}/config/go2_navigation.urdf:/work/go2_navigation.urdf:ro" \
  -v "${SUITE_DIR}/config/go2_nav_with_local_clear.xml:/work/go2_nav_with_local_clear.xml:ro" \
  -v "${SUITE_DIR}/scripts/go2_sensor_time_bridge.py:/work/go2_sensor_time_bridge.py:ro" \
  -v "${SUITE_DIR}/scripts/go2_accumulated_scan.py:/work/go2_accumulated_scan.py:ro" \
  -v "${MAP_DIR}:/work/maps:ro" \
  -v "${SUITE_DIR}/logs:/work/logs:rw" \
  "${IMAGE_NAME}" \
  bash -lc '
    set -eo pipefail
    source /opt/ros/humble/setup.bash
    source /unitree_ws/install/setup.bash
    source /go2_project_ws/install/setup.bash
    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    export CYCLONEDDS_URI=file:///work/cyclonedds.xml

    cleanup() {
      local pids
      pids="$(jobs -pr)"
      if [[ -n "${pids}" ]]; then
        kill ${pids} >/dev/null 2>&1 || true
      fi
    }
    trap cleanup EXIT
    trap "cleanup; exit 0" INT TERM

    run_driver() {
      # A failed WebRTC negotiation can leave a short-lived session on the
      # robot. Retry with backoff; a successful driver remains running.
      for attempt in 1 2 3; do
        echo "WebRTC connection attempt ${attempt}/3" \
          >> /work/logs/go2-project-driver.log
        ros2 run go2_robot_sdk go2_driver_node --ros-args \
          -p enable_video:=false -p decode_lidar:=false \
          -r /tf:=/go2_project_driver_tf_ignored \
          >> /work/logs/go2-project-driver.log 2>&1 || true
        if (( attempt < 3 )); then
          echo "WebRTC connection ended; retrying after 5 seconds" \
            >> /work/logs/go2-project-driver.log
          sleep 5
        fi
      done
      return 1
    }

    run_driver &
    driver_supervisor_pid=$!

    python3 /work/go2_sensor_time_bridge.py \
      > /work/logs/go2-project-time-bridge.log 2>&1 &
    ros2 run tf2_ros static_transform_publisher \
      --x "${MID360_X}" --y "${MID360_Y}" --z "${MID360_Z}" \
      --roll "${MID360_ROLL}" --pitch "${MID360_PITCH}" --yaw "${MID360_YAW}" \
      --frame-id base_link --child-frame-id livox_frame \
      > /work/logs/go2-project-lidar-tf.log 2>&1 &
    python3 /work/go2_accumulated_scan.py --ros-args \
      -p accumulation_time:=0.3 \
      -p min_height:=0.05 -p max_height:=1.50 \
      -p range_min:=0.30 -p range_max:=20.0 \
      -p sensor_x:="${MID360_X}" -p sensor_y:="${MID360_Y}" -p sensor_z:="${MID360_Z}" \
      -p sensor_roll:="${MID360_ROLL}" -p sensor_pitch:="${MID360_PITCH}" -p sensor_yaw:="${MID360_YAW}" \
      > /work/logs/go2-project-laserscan.log 2>&1 &
    ros2 run robot_state_publisher robot_state_publisher \
      /work/go2_navigation.urdf \
      > /work/logs/go2-project-robot-state-publisher.log 2>&1 &
    ros2 run twist_mux twist_mux --ros-args \
      --params-file /work/twist_mux.yaml \
      > /work/logs/go2-project-twist-mux.log 2>&1 &
    ros2 launch nav2_bringup localization_launch.py \
      map:="/work/maps/${MAP_BASENAME}" \
      params_file:=/work/nav2_params.yaml \
      use_sim_time:=False autostart:=True use_composition:=False \
      > /work/logs/go2-project-localization.log 2>&1 &
    ros2 launch nav2_bringup navigation_launch.py \
      params_file:=/work/nav2_params.yaml \
      use_sim_time:=False autostart:=True use_composition:=False \
      > /work/logs/go2-project-navigation.log 2>&1 &
    sleep 6
    LIBGL_ALWAYS_SOFTWARE=1 rviz2 -d /work/go2_project.rviz \
      > /work/logs/go2-project-rviz.log 2>&1 &
    wait "${driver_supervisor_pid}"
  '

driver_ready=false
for _ in $(seq 1 45); do
  if grep -q 'Robot 0 validated and ready' "${SUITE_DIR}/logs/go2-project-driver.log"; then
    driver_ready=true
    break
  fi
  if [[ "$(docker inspect -f '{{.State.Running}}' "${CONTAINER_NAME}" 2>/dev/null || true)" != "true" ]]; then
    echo "导航容器已退出；WebRTC 驱动日志：" >&2
    tail -n 30 "${SUITE_DIR}/logs/go2-project-driver.log" >&2
    docker rm -f "${CONTAINER_NAME}" >/dev/null 2>&1 || true
    exit 3
  fi
  sleep 1
done

if [[ "${driver_ready}" != "true" ]]; then
  echo "45 秒内三次 Go2 WebRTC 连接均失败，请检查是否有其他客户端占用连接。" >&2
  tail -n 30 "${SUITE_DIR}/logs/go2-project-driver.log" >&2
  docker rm -f "${CONTAINER_NAME}" >/dev/null 2>&1 || true
  exit 4
fi

echo "已启动项目原生导航链路：Nav2 -> twist_mux -> go2_driver_node -> Go2 WebRTC。"
echo "Go2 WebRTC 已连接并验证。"
echo "当前未发送导航目标；请先在 RViz 用 2D Pose Estimate 确认位姿。"
