#!/usr/bin/env bash
set -euo pipefail
TASK2_PROJECT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
TASK2_PYTHON="${TASK2_PYTHON:-/home/batchcom/miniconda3/envs/env_isaaclab/bin/python}"
mkdir -p "$TASK2_PROJECT/runs"
if "$TASK2_PYTHON" "$TASK2_PROJECT/tools_v8/stop_console.py" --project "$TASK2_PROJECT" > "$TASK2_PROJECT/runs/desktop_stop.log" 2>&1; then
  notify-send -i process-stop '任务2已停止' 'Agent、仿真、控制台和专用展示窗口已关闭。' 2>/dev/null || true
else
  notify-send -u critical -i dialog-error '任务2停止未完成' '请查看 runs/desktop_stop.log。' 2>/dev/null || true
  exit 1
fi
