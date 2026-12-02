#!/usr/bin/env bash
set -euo pipefail

containers=(
  go2-mapping
  go2-navigation-preflight
  go2-project-navigation
  go2-slam-preflight
  go2-model-visualization
  go2-camera-view
)

for container in "${containers[@]}"; do
  docker rm -f "${container}" >/dev/null 2>&1 || true
done

echo "已停止 Go2 建图、项目导航、导航预检、模型、相机和 RViz 容器。"
echo "基础容器 go2-edu-dev 保留运行，便于继续做状态检查。"
