#!/usr/bin/env bash
# Autoware 编译脚本 —— 参数固定在此，避免每次在命令行改 --cmake-args 触发全量重配置。
#
# 用法:
#   ./build.sh                    # 增量编译（只编改动过的包）
#   ./build.sh autoware_launch    # 只编某个包
#   ./build.sh --clean            # 清掉 build/install 后全量重编（慎用，3~4 小时）

set -e
cd "$(dirname "$0")"

# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash

# 内存护栏：make 每包最多 2 线程（24 核全开会 OOM，见部署笔记第四节）
export MAKEFLAGS="-j2"

CMAKE_ARGS=(
  -DCMAKE_BUILD_TYPE=Release
  -DBUILD_TESTING=OFF
  -DTINYXML2_LIBRARY=/usr/lib/x86_64-linux-gnu/libtinyxml2.so
)

if [ "${1:-}" = "--clean" ]; then
  echo ">>> 清除 build/ install/（全量重编）"
  rm -rf build install log
  set -- ""
fi

if [ -n "${1:-}" ]; then
  echo ">>> 只编译: $1"
  colcon build --symlink-install --packages-select "$1" \
    --parallel-workers 2 --cmake-args "${CMAKE_ARGS[@]}"
else
  echo ">>> 增量编译全部"
  colcon build --symlink-install --parallel-workers 2 \
    --cmake-args "${CMAKE_ARGS[@]}"
fi

echo
echo ">>> 完成。source install/setup.bash 后即可运行"
