#!/usr/bin/env bash
set -euo pipefail
TASK2_PROJECT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
TASK2_PYTHON="${TASK2_PYTHON:-/home/batchcom/miniconda3/envs/env_isaaclab/bin/python}"
TASK2_SCENE_INDEX="${TASK2_SCENE_INDEX:-$("$TASK2_PYTHON" -c 'import json,sys;print(json.load(open(sys.argv[1]))["scene_index"])' "$TASK2_PROJECT/config/platform.json")}"
TASK2_URL=http://127.0.0.1:31880
if [[ -z "${TASK2_MAINTENANCE_ASSETS:-}" && -f "$TASK2_PROJECT/../assets/maintenance_isaac_5_1/.prepared" ]]; then
  TASK2_MAINTENANCE_ASSETS="$(realpath "$TASK2_PROJECT/../assets/maintenance_isaac_5_1")"
  export TASK2_MAINTENANCE_ASSETS
fi
cd "$TASK2_PROJECT"
mkdir -p runs
if ! curl -fsS "$TASK2_URL/health" >/dev/null 2>&1; then
  nohup "$TASK2_PYTHON" -u -m closed_loop_v8.console \
    --prewarm \
    --scene-index "$TASK2_SCENE_INDEX" \
    --llm-config "$TASK2_PROJECT/config/llm.local.json" \
    > "$TASK2_PROJECT/runs/robot_console.log" 2>&1 < /dev/null &
  printf '%s\n' "$!" > "$TASK2_PROJECT/runs/console.pid"
  for TASK2_WAIT in {1..40}; do
    if curl -fsS "$TASK2_URL/health" >/dev/null 2>&1; then break; fi
    sleep .25
  done
fi
curl -fsS "$TASK2_URL/health" >/dev/null
if [[ "${1:-}" == --no-browser ]]; then printf '%s\n' "$TASK2_URL"; exit 0; fi
if [[ -z "${DISPLAY:-}" && -S /tmp/.X11-unix/X1 ]]; then export DISPLAY=:1; fi
if [[ -z "${XAUTHORITY:-}" && -f /home/batchcom/.Xauthority ]]; then export XAUTHORITY=/home/batchcom/.Xauthority; fi
if [[ -n "${DISPLAY:-}" ]]; then
  TASK2_BROWSER_PROFILE="$TASK2_PROJECT/runs/console-browser-profile/$(hostname)"
  # The dashboard displays Isaac-rendered JPEGs. Avoid the Xvnc Chrome GPU
  # compositor path that crashed; Isaac keeps its own GPU rendering.
  nohup google-chrome --app="$TASK2_URL" --start-maximized --no-first-run --no-default-browser-check \
    --disable-gpu --disable-dev-shm-usage --user-data-dir="$TASK2_BROWSER_PROFILE" \
    > "$TASK2_PROJECT/runs/console_browser.log" 2>&1 < /dev/null &
fi
printf '%s\n' "$TASK2_URL"
