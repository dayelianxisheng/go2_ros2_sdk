#!/usr/bin/env bash
set -Eeuo pipefail

ACTION="${1:-status}"
HOST="${MID360_SSH_HOST:-unitree@192.168.123.18}"
BASE="${MID360_RUNTIME:-/home/unitree/go2-fire-inspection-runtime}"

case "${ACTION}" in
  start)
    ssh -o ConnectTimeout=5 "${HOST}" "bash -s" <<EOF
set -Ee
base='${BASE}'
ws="\${base}/livox_ws_13eb05e"
driver="\${ws}/install/livox_ros_driver2/lib/livox_ros_driver2/livox_ros_driver2_node"
config="\${base}/config/MID360_onboard_192.168.123.18.json"
cyclone="\${base}/config/orin_eth0_large_rx.xml"
log="\${base}/logs/mid360_pointcloud2_live.log"
pidfile="\${base}/logs/mid360_pointcloud2_live.pid"

mkdir -p "\${base}/logs"
existing="\$(pgrep -f "^\${driver}( |\$)" || true)"
if [[ -n "\${existing}" ]]; then
  echo "PASS MID-360 driver already running: \${existing}"
  exit 0
fi

if (( \$(sysctl -n net.core.rmem_max) < 16777216 )); then
  echo "ERROR UDP receive buffer is below 16 MiB" >&2
  echo "Run once on the expansion computer:" >&2
  echo "  sudo sysctl -w net.core.rmem_max=16777216 net.core.rmem_default=16777216" >&2
  exit 2
fi

source /opt/ros/foxy/setup.bash
source /home/unitree/cyclonedds_ws/install/setup.bash
source "\${ws}/install/setup.bash"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="\${cyclone}"
export ROS_DOMAIN_ID=0
export LD_LIBRARY_PATH="\${base}/install/Livox-SDK2-f5d9375/lib:\${LD_LIBRARY_PATH:-}"

nohup "\${driver}" --ros-args \
  -p xfer_format:=0 \
  -p multi_topic:=0 \
  -p data_src:=0 \
  -p publish_freq:=10.0 \
  -p output_data_type:=0 \
  -p frame_id:=livox_frame \
  -p user_config_path:="\${config}" \
  -p cmdline_input_bd_code:=livox0000000001 \
  >"\${log}" 2>&1 </dev/null &
echo \$! >"\${pidfile}"
sleep 5
pid="\$(cat "\${pidfile}")"
kill -0 "\${pid}"
grep -q 'publish use PointCloud2 format' "\${log}"
echo "PASS MID-360 PointCloud2 driver started: pid=\${pid}"
EOF
    ;;
  stop)
    ssh -o ConnectTimeout=5 "${HOST}" "bash -s" <<EOF
base='${BASE}'
driver="\${base}/livox_ws_13eb05e/install/livox_ros_driver2/lib/livox_ros_driver2/livox_ros_driver2_node"
pids="\$(pgrep -f "^\${driver}( |\$)" || true)"
if [[ -z "\${pids}" ]]; then
  echo "PASS MID-360 driver already stopped"
  exit 0
fi
kill -INT \${pids}
for _ in \$(seq 1 30); do
  pgrep -f "^\${driver}( |\$)" >/dev/null || { echo "PASS MID-360 driver stopped"; exit 0; }
  sleep 0.1
done
kill -TERM \${pids} 2>/dev/null || true
echo "PASS MID-360 driver stopped"
EOF
    ;;
  status)
    ssh -o ConnectTimeout=5 "${HOST}" "bash -s" <<EOF
base='${BASE}'
driver="\${base}/livox_ws_13eb05e/install/livox_ros_driver2/lib/livox_ros_driver2/livox_ros_driver2_node"
pids="\$(pgrep -f "^\${driver}( |\$)" || true)"
if [[ -n "\${pids}" ]]; then
  echo "RUNNING MID-360 driver: \${pids}"
else
  echo "STOPPED MID-360 driver"
  exit 1
fi
EOF
    ;;
  *)
    echo "Usage: $0 {start|stop|status}" >&2
    exit 2
    ;;
esac
