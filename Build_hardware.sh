#!/bin/bash
# 実機用 UI / snake_controller / C2E bridge / RViz をビルドして起動する。

cd "$(dirname "$0")" || exit 1
clear

# 前回の起動が残っていれば止める。ros2 には Ctrl+C と同じ SIGINT を送り、
# 終了するまで最大 10 秒待つ。
pkill -INT -x ros2
for _ in $(seq 20); do
  pgrep -x ros2 > /dev/null || break
  sleep 0.5
done

# 古いCMake codemodel/cacheが残っている場合も含めて再構成してビルドする。
colcon build --cmake-clean-cache || exit 1
source install/setup.bash
ros2 launch snake_bringup snake_hardware.launch.py "$@"
