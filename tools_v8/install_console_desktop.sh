#!/usr/bin/env bash
set -euo pipefail
TASK2_PROJECT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
TASK2_DESKTOP="$(xdg-user-dir DESKTOP 2>/dev/null || printf '%s/Desktop' "$HOME")"
TASK2_LAUNCHERS="$TASK2_PROJECT/deployment/desktop"
mkdir -p "$TASK2_DESKTOP" "$TASK2_LAUNCHERS"
cat > "$TASK2_LAUNCHERS/Robot-Agent-Console.desktop" <<EOF
[Desktop Entry]
Version=1.0
Type=Application
Name=启动 Agent 控制台
Name[zh_CN]=启动 Agent 控制台
Comment=Live Isaac simulation and Agent task console
Exec=$TASK2_PROJECT/tools_v8/start_console.sh
Icon=applications-science
Terminal=false
Categories=Science;Robotics;
EOF
cat > "$TASK2_LAUNCHERS/Stop-Robot-Agent-Console.desktop" <<EOF
[Desktop Entry]
Version=1.0
Type=Application
Name=停止 Agent 和控制台
Name[zh_CN]=停止 Agent 和控制台
Comment=Stop Task2 model requests, simulation, console and its browser
Exec=$TASK2_PROJECT/tools_v8/stop_console.sh
Icon=process-stop
Terminal=false
Categories=Science;Robotics;
EOF
cp -- "$TASK2_LAUNCHERS/Robot-Agent-Console.desktop" "$TASK2_DESKTOP/Robot-Agent-Console.desktop"
cp -- "$TASK2_LAUNCHERS/Stop-Robot-Agent-Console.desktop" "$TASK2_DESKTOP/Stop-Robot-Agent-Console.desktop"
chmod +x "$TASK2_LAUNCHERS/Robot-Agent-Console.desktop" "$TASK2_LAUNCHERS/Stop-Robot-Agent-Console.desktop" "$TASK2_DESKTOP/Robot-Agent-Console.desktop" "$TASK2_DESKTOP/Stop-Robot-Agent-Console.desktop" "$TASK2_PROJECT/tools_v8/start_console.sh" "$TASK2_PROJECT/tools_v8/stop_console.sh"
gio set "$TASK2_DESKTOP/Robot-Agent-Console.desktop" metadata::trusted true 2>/dev/null || true
gio set "$TASK2_DESKTOP/Stop-Robot-Agent-Console.desktop" metadata::trusted true 2>/dev/null || true
for TASK2_ENTRY in "$TASK2_DESKTOP/Robot-Agent-Console.desktop" "$TASK2_DESKTOP/Stop-Robot-Agent-Console.desktop"; do
  TASK2_CHECKSUM="$(sha256sum "$TASK2_ENTRY")"
  gio set -t string "$TASK2_ENTRY" metadata::xfce-exe-checksum "${TASK2_CHECKSUM%% *}" 2>/dev/null || true
done
printf '%s\n' "$TASK2_DESKTOP/Robot-Agent-Console.desktop"
printf '%s\n' "$TASK2_DESKTOP/Stop-Robot-Agent-Console.desktop"
