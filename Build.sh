#!/bin/bash
# ビルドしてから通常の bringup（snake_bringup.launch.py）を起動する。
# 引数は launch にそのまま渡す（例: ./Build.sh controller_lift:=false）。

cd "$(dirname "$0")" || exit 1
clear

# 前回の起動が残っていれば止める。ros2 には Ctrl+C と同じ SIGINT を送り、
# 終了するまで最大 10 秒待つ。
pkill -INT -x ros2
for _ in $(seq 20); do
  pgrep -x ros2 > /dev/null || break
  sleep 0.5
done
# Gazebo が残っていれば止める
pkill -f "gz sim"

colcon build || exit 1
source install/setup.bash
ros2 launch snake_bringup snake_bringup.launch.py "$@"
