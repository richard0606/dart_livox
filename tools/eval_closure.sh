#!/usr/bin/env bash
# 精度评测：回放数据集 -> 记录里程计 -> 计算轨迹长度与闭合误差
#
# 用法:
#   ./eval_closure.sh <数据集目录> [标签]
#   例: ./eval_closure.sh ~/bags/1031_0153_room1 tune_v2
#
# 输出: ~/bags/<数据集>/eval_<标签>.txt 与 trajectory_<标签>.csv
#
# 停止进程统一用 stop_pid/stop_pat（L-08）：先 SIGINT，等最多 2s 让其收尾（落盘、关文件），
# 仍活着再 SIGKILL。以前对 traj_recorder 直接 kill -9，缓冲区里的轨迹全丢。
set -uo pipefail

DS="${1:-}"
TAG="${2:-$(date +%H%M)}"

if [ -z "$DS" ] || [ ! -d "$DS" ]; then
  echo "用法: $0 <数据集目录> [标签]"
  ls -1 "${BAGS_ROOT:-$HOME/bags}" 2>/dev/null | sed 's/^/  /'
  exit 1
fi

CSV="$DS/trajectory_${TAG}.csv"
OUT="$DS/eval_${TAG}.txt"

set +u
source /opt/ros/humble/setup.bash
[ -f "$HOME/ws_livox/install/setup.bash" ] && source "$HOME/ws_livox/install/setup.bash"
set -u

STOP_WAIT=2
alive() { kill -0 "$1" 2>/dev/null; }

# stop_pid <pid>：SIGINT -> 等待 -> SIGKILL
stop_pid() {
  local pid="$1" waited=0
  alive "$pid" || return 0
  kill -INT "$pid" 2>/dev/null || true
  while alive "$pid" && [ "$waited" -lt "$STOP_WAIT" ]; do sleep 0.5; waited=$((waited + 1)); done
  alive "$pid" && kill -KILL "$pid" 2>/dev/null || true
}

# stop_pattern <ps 正则>：对所有匹配 pid 执行 stop_pid（regex 里用 [f]oo 技巧避免匹配到 grep 自身）
stop_pattern() {
  local p
  for p in $(ps -eo pid,args | grep -E "$1" | awk '{print $1}'); do
    stop_pid "$p"
  done
}

# 清理可能残留的实例，避免话题混数据
stop_pattern "[f]astlio_mapping"
stop_pattern "[t]raj_recorder.py"
sleep 1

rm -f "$CSV"
nohup python3 "$HOME/ws_livox/tools/traj_recorder.py" "$CSV" > /tmp/traj_rec.log 2>&1 &
REC_PID=$!
sleep 2

echo "回放中（约 60s），标签=$TAG"
"$HOME/ws_livox/tools/replay.sh" "$DS" > /tmp/eval_replay.log 2>&1 &
REPLAY_PID=$!

# 等回放结束（replay.sh 会一直 wait fast_lio，用日志判断）
for _ in $(seq 1 120); do
  grep -q "回放结束" /tmp/eval_replay.log 2>/dev/null && break
  sleep 2
done
sleep 3

# 先停记录器（SIGINT 让它 flush + close），再停 FAST-LIO 与回放脚本
stop_pid "$REC_PID"
stop_pattern "[f]astlio_mapping|[r]viz2"
alive "$REPLAY_PID" && stop_pid "$REPLAY_PID"

if [ ! -s "$CSV" ]; then
  echo "[错误] 没有采到轨迹，看 /tmp/traj_rec.log 与 /tmp/eval_replay.log"
  exit 1
fi

python3 - "$CSV" "$OUT" "$TAG" <<'PY'
import sys, numpy as np
csv, out, tag = sys.argv[1], sys.argv[2], sys.argv[3]
d = np.loadtxt(csv, delimiter=",", skiprows=1)
if d.ndim == 1: d = d[None, :]
x, y, z = d[:,1], d[:,2], d[:,3]
L = float(np.sum(np.linalg.norm(np.diff(np.stack([x,y,z],1), axis=0), axis=1)))
closed = float(np.linalg.norm([x[-1]-x[0], y[-1]-y[0], z[-1]-z[0]]))
ratio = closed / L * 100 if L > 0 else 0
lines = [
    f"标签            {tag}",
    f"采样点          {len(d)}",
    f"轨迹长度        {L:.2f} m",
    f"起点            ({x[0]:.2f}, {y[0]:.2f}, {z[0]:.2f})",
    f"终点            ({x[-1]:.2f}, {y[-1]:.2f}, {z[-1]:.2f})",
    f"闭合误差        {closed:.2f} m",
    f"闭合误差率      {ratio:.2f} %",
    f"z 终点偏差      {z[-1]-z[0]:.2f} m",
    f"z 起伏幅度      {z.max()-z.min():.2f} m",
]
open(out,"w").write("\n".join(lines)+"\n")
print("\n".join(lines))
PY

echo "结果已存: $OUT"
