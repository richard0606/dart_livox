#!/usr/bin/env bash
# DART 雷达整套启动：Livox MID-360 驱动 + FAST-LIO + 目标检测
#
# 由 dart_lidar.service 调用；也可以手动运行。
# 内置看门狗（L-06）：
#   - 节点存活：timeout 5 ros2 node list --no-daemon 一次取全表再比对，缺失的再用 pgrep -x 兜底，
#     不依赖 ros2 daemon（daemon 挂掉时 ros2 CLI 会一直卡住，老脚本就被这个卡死过）；
#   - 心跳：/lidar/air_target 每个点云帧都会发（学习期/无目标时发空数组），3 秒收不到算异常；
#   - 两项任一连续 2 次失败才重启整套，避免单次 ros2 CLI 抖动误重启；
#   - 每个 ros2 launch 用 setsid 自成进程组，停止时整组 SIGINT → 最多 8s → SIGKILL → 确认退出再重启。
# 日志写到 ~/ws_livox/lidar_logs/，每次重启把上一份归档为 *.log.1。

set -u

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_PARENT="$(cd "$WS_DIR/.." && pwd)"

# 剔除 MVS 自带的旧版 libusb（与视觉工作区同样的坑）
export LD_LIBRARY_PATH="$(echo "${LD_LIBRARY_PATH:-}" | tr ':' '\n' \
  | grep -v '^/opt/MVS/lib' | grep -v '^$' | paste -sd:)"
export LD_LIBRARY_PATH="/usr/lib/x86_64-linux-gnu:/lib/x86_64-linux-gnu:${LD_LIBRARY_PATH}"

set +u
source /opt/ros/humble/setup.bash
# 工作区 install 既可能在仓库本身（colcon build 在仓库根），也可能在上级 ws 目录
if [ -f "$WS_DIR/install/setup.bash" ]; then
  source "$WS_DIR/install/setup.bash"
elif [ -f "$WS_PARENT/install/setup.bash" ]; then
  source "$WS_PARENT/install/setup.bash"
else
  echo "[lidar] 找不到 install/setup.bash（$WS_DIR 或 $WS_PARENT），请先 colcon build" >&2
  exit 1
fi
set -u
INSTALL_DIR="$(dirname "$(ros2 pkg prefix lidar_sector_tools 2>/dev/null)" 2>/dev/null || true)"

LOG_DIR="${LIDAR_LOG_DIR:-$HOME/ws_livox/lidar_logs}"
mkdir -p "$LOG_DIR"

CHECK_INTERVAL=5         # 看门狗周期（秒）
STARTUP_GRACE=20         # 启动后宽限期，期间不做心跳判定（驱动+FAST-LIO 初始化）
HEARTBEAT_TOPIC=/lidar/air_target
MISS_MAX=2               # 连续失败次数阈值
STOP_WAIT_S=8            # SIGINT 后最多等这么久再 SIGKILL

# 节点名 -> 可执行文件名（pgrep -x 兜底用）
MONITORED=(
  "/livox_lidar_publisher livox_ros_driver2"
  "/laser_mapping fastlio_mapping"
  "/dart_lidar_targets dart_lidar_targets"
)

rotate_logs() {
  local f
  for f in livox fastlio targets; do
    if [ -f "$LOG_DIR/$f.log" ]; then
      mv -f "$LOG_DIR/$f.log" "$LOG_DIR/$f.log.1" 2>/dev/null || true
    fi
  done
}

CHILD_PIDS=()            # 各 ros2 launch 的 pid（setsid 后 pgid == pid）

launch_pgid() {
  # setsid 之后进程组号 == 子进程 pid；若 setsid 退化为同组，取 ps 的 pgid
  ps -o pgid= -p "$1" 2>/dev/null | tr -d ' '
}

start_stack() {
  rotate_logs
  echo "[lidar] starting livox driver"
  setsid ros2 launch livox_ros_driver2 msg_MID360_launch.py > "$LOG_DIR/livox.log" 2>&1 &
  CHILD_PIDS+=($!)
  sleep 4
  echo "[lidar] starting FAST-LIO"
  setsid ros2 launch fast_lio mapping.launch.py rviz:=false > "$LOG_DIR/fastlio.log" 2>&1 &
  CHILD_PIDS+=($!)
  sleep 8
  echo "[lidar] starting dart_lidar_targets"
  setsid ros2 launch lidar_sector_tools dart_lidar_targets.launch.py > "$LOG_DIR/targets.log" 2>&1 &
  CHILD_PIDS+=($!)
  echo "[lidar] pids: ${CHILD_PIDS[*]}"
}

stop_stack() {
  local p pgid waited any exe
  for p in "${CHILD_PIDS[@]:-}"; do
    [ -n "$p" ] || continue
    kill -0 "$p" 2>/dev/null || continue
    pgid=$(launch_pgid "$p")
    if [ -n "$pgid" ] && [ "$pgid" != "$(launch_pgid $$)" ]; then
      kill -INT -- "-$pgid" 2>/dev/null || true
    else
      kill -INT "$p" 2>/dev/null || true
    fi
  done
  waited=0
  while [ "$waited" -lt "$STOP_WAIT_S" ]; do
    any=0
    for p in "${CHILD_PIDS[@]:-}"; do
      [ -n "$p" ] && kill -0 "$p" 2>/dev/null && any=1
    done
    [ "$any" -eq 0 ] && break
    sleep 1
    waited=$((waited + 1))
  done
  for p in "${CHILD_PIDS[@]:-}"; do
    [ -n "$p" ] || continue
    if kill -0 "$p" 2>/dev/null; then
      pgid=$(launch_pgid "$p")
      echo "[lidar] pid $p 未在 ${STOP_WAIT_S}s 内退出，SIGKILL 进程组 ${pgid:-$p}"
      if [ -n "$pgid" ] && [ "$pgid" != "$(launch_pgid $$)" ]; then
        kill -KILL -- "-$pgid" 2>/dev/null || true
      else
        kill -KILL "$p" 2>/dev/null || true
      fi
    fi
  done
  # launch 偶尔会留下子节点（SIGINT 转发超时），按本工作区 install 路径兜底清理。
  # 只匹配本工作区的可执行文件路径，不会误杀其他 ROS 工作区的进程。
  if [ -n "${INSTALL_DIR:-}" ] && [ -d "$INSTALL_DIR" ]; then
    pkill -KILL -f "$INSTALL_DIR" 2>/dev/null || true
  fi
  # 最后兜底：确认三个节点可执行文件都不在了（launch 异常退出留下的孤儿）。
  # 注意 pkill -x 按可执行名匹配，若同机还跑着别的 ROS 工作区的同名节点也会被杀，
  # 只适合发射器这种独占机器；桌面调试时请注释掉这段。
  for exe in "${MONITORED[@]}"; do
    set -- $exe
    pkill -KILL -x "$2" 2>/dev/null || true
  done
  sleep 1
  for p in "${CHILD_PIDS[@]:-}"; do
    [ -n "$p" ] && kill -0 "$p" 2>/dev/null && echo "[lidar] 警告：pid $p 仍存活"
  done
  wait 2>/dev/null || true
  CHILD_PIDS=()
}

cleanup() {
  trap - SIGTERM SIGINT
  echo "[lidar] 收到停止信号，关闭整套"
  stop_stack
  exit 0
}
trap cleanup SIGTERM SIGINT

# 心跳：HEARTBEAT_TOPIC 3 秒内要有任何一帧（空数组也算）
heartbeat_ok() {
  timeout 3 ros2 topic echo --once --no-daemon "$HEARTBEAT_TOPIC" >/dev/null 2>&1
}

# 一次取全节点表；缺失的节点再用进程名兜底。返回 0=全在，1=有缺失（输出缺失节点名）
check_nodes() {
  local listing pair name exe missing=""
  listing="$(timeout 5 ros2 node list --no-daemon 2>/dev/null || true)"
  for pair in "${MONITORED[@]}"; do
    set -- $pair
    name="$1"; exe="$2"
    if ! grep -qx "$name" <<< "$listing"; then
      pgrep -x "$exe" >/dev/null 2>&1 || missing="$missing $name"
    fi
  done
  if [ -n "$missing" ]; then
    echo "[lidar] watchdog: 节点缺失:${missing}"
    return 1
  fi
  return 0
}

echo "[lidar] 工作区: $WS_DIR, install: ${INSTALL_DIR:-?}, 日志: $LOG_DIR"
MISS_NODE=0
MISS_HB=0
while true; do
  start_stack
  echo "[lidar] 启动完成，${STARTUP_GRACE}s 后开始看门狗"
  sleep "$STARTUP_GRACE"
  MISS_NODE=0
  MISS_HB=0
  while true; do
    sleep "$CHECK_INTERVAL"
    if check_nodes; then MISS_NODE=0; else MISS_NODE=$((MISS_NODE + 1)); fi

    if heartbeat_ok; then
      MISS_HB=0
    else
      MISS_HB=$((MISS_HB + 1))
      echo "[lidar] watchdog: 心跳 $HEARTBEAT_TOPIC 超时 (${MISS_HB}/${MISS_MAX})"
    fi

    if [ "$MISS_NODE" -ge "$MISS_MAX" ] || [ "$MISS_HB" -ge "$MISS_MAX" ]; then
      echo "[lidar] watchdog: restarting stack (node=${MISS_NODE} hb=${MISS_HB})"
      stop_stack
      sleep 2
      break
    fi
  done
done
