#!/usr/bin/env bash
# 启动 / 重启 CARLA DT 控制台。
#   - 未运行：前台启动（Ctrl-C 结束）
#   - 已在运行：自动重启，用于加载 backend/*.py 的修改
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"

PORT="${CARLADT_HTTP_PORT:-8765}"
HOST="${CARLADT_HTTP_HOST:-0.0.0.0}"
SERVICE="carladt-console.service"
CONSOLE_PYTHON="${CARLADT_SERVICE_PYTHON:-$PWD/.venv/bin/python}"

if ! "$CONSOLE_PYTHON" -c 'import fastapi,uvicorn,websockets,psutil' 2>/dev/null; then
  echo '缺少网页服务依赖。请先按照 README.md 创建 .venv 并安装 requirements.lock。' >&2
  exit 1
fi
if [[ ! -f frontend/dist/index.html ]]; then
  npm run build
fi

port_busy() { ss -ltn 2>/dev/null | grep -q "[:.]${PORT} "; }
wait_ready() {
  for _ in $(seq 1 30); do
    if curl -sf -o /dev/null --max-time 1 "http://127.0.0.1:${PORT}/api/health"; then return 0; fi
    sleep 0.5
  done
  return 1
}

if systemctl is-active --quiet "$SERVICE" 2>/dev/null || port_busy; then
  echo "检测到控制台已在运行（端口 ${PORT}），正在重启以加载最新代码 …"

  if systemctl list-unit-files "$SERVICE" >/dev/null 2>&1 \
     && systemctl is-active --quiet "$SERVICE" 2>/dev/null; then
    sudo -n systemctl restart "$SERVICE" 2>/dev/null \
      || sudo systemctl restart "$SERVICE"
  else
    pkill -f 'uvicorn[ ]backend[.]app:app' 2>/dev/null || true
    sleep 2
    setsid nohup "$CONSOLE_PYTHON" -m uvicorn backend.app:app \
      --host "$HOST" --port "$PORT" --timeout-graceful-shutdown 3 \
      > runtime/console.log 2>&1 < /dev/null &
  fi

  if wait_ready; then
    IP=$(hostname -I | awk '{print $1}')
    echo "重启完成 → http://${IP}:${PORT}"
    exit 0
  fi
  echo "重启后健康检查失败，请查看 runtime/console.log" >&2
  tail -n 20 runtime/console.log >&2 || true
  exit 1
fi

IP=$(hostname -I | awk '{print $1}')
printf 'CARLA DT Console → http://%s:%s\n' "${IP}" "${PORT}"
exec "$CONSOLE_PYTHON" -m uvicorn backend.app:app \
  --host "$HOST" --port "$PORT" --timeout-graceful-shutdown 3
