#!/usr/bin/env bash
set -Eeuo pipefail

REPO_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
NAV_DIR="${REPO_DIR}/mid360_nav"
DEFAULT_MAP="${NAV_DIR}/maps/mid360_map_v2_20261201.yaml"
ROBOT_IP="${ROBOT_IP:-192.168.123.161}"
ROBOT_NIC="${ROBOT_NIC:-enp5s0}"
IMAGE="${GO2_NAV_IMAGE:-go2-project-nav:local}"

usage() {
  cat <<'EOF'
Go2 EDU + MID-360 工程入口

用法：
  ./go2.sh doctor                  运行前检查
  ./go2.sh mapping                 启动建图
  ./go2.sh save [地图名]          保存地图
  ./go2.sh navigation [地图.yaml]   启动导航
  ./go2.sh status                  检查当前系统
  ./go2.sh rviz                    仅重启导航 RViz
  ./go2.sh logs [driver|nav|slam]  查看日志
  ./go2.sh shell                   进入当前运行容器
  ./go2.sh stop                    停止系统
EOF
}

die() {
  echo "ERROR: $*" >&2
  exit 1
}

active_container() {
  if [[ "$(docker inspect -f '{{.State.Running}}' go2-project-navigation 2>/dev/null || true)" == "true" ]]; then
    echo go2-project-navigation
  elif [[ "$(docker inspect -f '{{.State.Running}}' go2-mapping 2>/dev/null || true)" == "true" ]]; then
    echo go2-mapping
  else
    return 1
  fi
}

doctor() {
  local failed=0

  command -v docker >/dev/null || { echo "FAIL docker 未安装"; failed=1; }
  docker info >/dev/null 2>&1 || { echo "FAIL Docker daemon 不可用"; failed=1; }
  docker image inspect "${IMAGE}" >/dev/null 2>&1 \
    && echo "PASS 镜像 ${IMAGE}" \
    || { echo "FAIL 镜像 ${IMAGE} 不存在"; failed=1; }

  [[ -d "/sys/class/net/${ROBOT_NIC}" ]] \
    && [[ "$(cat "/sys/class/net/${ROBOT_NIC}/operstate")" == "up" ]] \
    && echo "PASS 网卡 ${ROBOT_NIC}" \
    || { echo "FAIL 网卡 ${ROBOT_NIC} 未连接"; failed=1; }

  ping -c 1 -W 1 "${ROBOT_IP}" >/dev/null 2>&1 \
    && echo "PASS Go2 ${ROBOT_IP}" \
    || { echo "FAIL Go2 ${ROBOT_IP} 不可达"; failed=1; }

  [[ -f "${DEFAULT_MAP}" ]] \
    && echo "PASS 默认地图 $(basename "${DEFAULT_MAP}")" \
    || { echo "FAIL 默认地图不存在"; failed=1; }

  if (( failed == 0 )); then
    sensor_topics="$(docker run --rm --network host \
      -v "${NAV_DIR}/config/cyclonedds.xml:/work/cyclonedds.xml:ro" \
      "${IMAGE}" bash -lc '
        source /opt/ros/humble/setup.bash
        source /unitree_ws/install/setup.bash
        source /go2_project_ws/install/setup.bash
        export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
        export CYCLONEDDS_URI=file:///work/cyclonedds.xml
        timeout 8 ros2 topic list
      ' 2>/dev/null || true)"
    if grep -qx /utlidar/cloud_base <<<"${sensor_topics}" \
      && grep -qx /utlidar/robot_odom <<<"${sensor_topics}"; then
      echo "PASS MID-360 点云与里程计"
    else
      echo "FAIL MID-360 DDS 数据不完整"
      failed=1
    fi
  fi

  (( failed == 0 )) || exit 1
  echo "READY"
}

resolve_map() {
  local requested="${1:-${DEFAULT_MAP}}"
  if [[ -f "${requested}" ]]; then
    realpath "${requested}"
  elif [[ -f "${NAV_DIR}/maps/${requested}" ]]; then
    realpath "${NAV_DIR}/maps/${requested}"
  elif [[ -f "${NAV_DIR}/maps/${requested}.yaml" ]]; then
    realpath "${NAV_DIR}/maps/${requested}.yaml"
  else
    die "找不到地图：${requested}"
  fi
}

status() {
  local container
  container="$(active_container)" || die "建图/导航未运行"
  echo "RUNNING ${container}"

  if [[ "${container}" == "go2-project-navigation" ]]; then
    "${NAV_DIR}/scripts/check_go2_project_navigation.sh"
  else
    docker exec "${container}" bash -lc '
      source /opt/ros/humble/setup.bash
      source /unitree_ws/install/setup.bash
      source /go2_project_ws/install/setup.bash
      export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
      export CYCLONEDDS_URI=file:///work/cyclonedds.xml
      ros2 node list | grep -q /slam_toolbox
      ros2 topic list | grep -qx /scan
    ' || die "建图节点或 /scan 异常"
    echo "PASS SLAM Toolbox 与 /scan 正常"
  fi
}

show_logs() {
  local kind="${1:-nav}"
  local file
  case "${kind}" in
    driver) file="${NAV_DIR}/logs/go2-project-driver.log" ;;
    nav)    file="${NAV_DIR}/logs/go2-project-navigation.log" ;;
    slam)   file="${NAV_DIR}/logs/go2-mapping-slam.log" ;;
    *) die "日志类型只能是 driver、nav 或 slam" ;;
  esac
  [[ -f "${file}" ]] || die "日志不存在：${file}"
  tail -n 80 -f "${file}"
}

command="${1:-help}"
shift || true

case "${command}" in
  doctor)
    doctor
    ;;
  mapping)
    "${NAV_DIR}/scripts/start_go2_mapping.sh"
    ;;
  save)
    "${NAV_DIR}/scripts/save_go2_map.sh" "${1:-go2_map_$(date +%Y%m%d_%H%M%S)}"
    ;;
  navigation|nav)
    map_file="$(resolve_map "${1:-}")"
    ROBOT_IP="${ROBOT_IP}" GO2_NAV_IMAGE="${IMAGE}" \
      "${NAV_DIR}/scripts/start_go2_project_navigation.sh" "${map_file}"
    ;;
  status)
    status
    ;;
  rviz)
    "${NAV_DIR}/scripts/restart_go2_project_rviz.sh"
    ;;
  logs)
    show_logs "${1:-nav}"
    ;;
  shell)
    container="$(active_container)" || die "建图/导航未运行"
    exec docker exec -it "${container}" bash
    ;;
  stop)
    "${NAV_DIR}/scripts/stop_go2_apps.sh"
    ;;
  help|-h|--help)
    usage
    ;;
  *)
    usage >&2
    exit 2
    ;;
esac
