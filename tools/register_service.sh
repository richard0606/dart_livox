#!/usr/bin/env bash
# 注册 / 更新 dart_lidar.service（L-07）
#
# 以前仓库里的 dart_lidar.service 把 User=nuc、HOME=/home/nuc、
# ExecStart=/home/nuc/ws_livox/run_lidar_stack.sh 写死了，换机器就得手改三处，
# 忘改一处服务就起不来（ExecStart 路径不对）或以错误用户跑。
# 本脚本按当前用户与仓库实际位置生成 service 文件，不再需要手改。
#
# 用法（必须 root）：
#   sudo ./tools/register_service.sh            # 生成 + 开机自启 + 立即启动
#   sudo ./tools/register_service.sh --no-start # 只生成并启用，不立即启动
set -e

USER_NAME="${SUDO_USER:-$(whoami)}"
HOME_DIR="$(eval echo "~$USER_NAME")"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
RUN_SCRIPT="$REPO_DIR/run_lidar_stack.sh"
SERVICE_NAME="dart_lidar.service"
SERVICE_PATH="/etc/systemd/system/$SERVICE_NAME"
START_NOW=1
[ "${1:-}" = "--no-start" ] && START_NOW=0

if [ "$(id -u)" -ne 0 ]; then
  echo "请用 sudo 运行：sudo $0 $*" >&2
  exit 1
fi
if [ ! -x "$RUN_SCRIPT" ]; then
  echo "找不到可执行脚本: $RUN_SCRIPT（chmod +x 后重试）" >&2
  exit 1
fi

# TimeoutStopSec 必须 > run_lidar_stack.sh 里整组退出的等待上限 STOP_WAIT_S(8s)+兜底清理，
# 否则 systemd 会在脚本还没收完子进程时直接 SIGKILL。
# KillMode=control-group：服务停止时连 launch 子节点一起带走。
echo "Generating $SERVICE_PATH (user=$USER_NAME, ExecStart=$RUN_SCRIPT)..."
cat > "$SERVICE_PATH" <<EOF
[Unit]
Description=DART Lidar Stack (Livox MID-360 + FAST-LIO + Target Detection)
After=network-online.target
Wants=network-online.target

[Service]
User=$USER_NAME
Type=simple
Environment=HOME=$HOME_DIR
ExecStart=$RUN_SCRIPT
Restart=on-failure
RestartSec=10
TimeoutStopSec=15
KillMode=control-group
StandardOutput=journal
StandardError=journal

[Install]
WantedBy=multi-user.target
EOF
chmod 644 "$SERVICE_PATH"

systemctl daemon-reload
systemctl enable "$SERVICE_NAME" >/dev/null
if [ "$START_NOW" -eq 1 ]; then
  systemctl restart "$SERVICE_NAME"
  echo "Service $SERVICE_NAME registered, enabled and (re)started."
else
  echo "Service $SERVICE_NAME registered and enabled (not started)."
fi
echo "日志：journalctl -u $SERVICE_NAME -f   或   ~/ws_livox/lidar_logs/"
