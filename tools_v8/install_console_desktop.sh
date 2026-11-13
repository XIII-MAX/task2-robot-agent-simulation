#!/usr/bin/env bash
set -euo pipefail
TASK2_PROJECT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
TASK2_DESKTOP="$(xdg-user-dir DESKTOP 2>/dev/null || printf '%s/Desktop' "$HOME")"
mkdir -p "$TASK2_DESKTOP"
cat > "$TASK2_DESKTOP/Robot-Agent-Console.desktop" <<EOF
[Desktop Entry]
Version=1.0
Type=Application
Name=Robot Agent Console
Comment=Live Isaac simulation and Agent task console
Exec=$TASK2_PROJECT/tools_v8/start_console.sh
Icon=applications-science
Terminal=false
Categories=Science;Robotics;
EOF
chmod +x "$TASK2_DESKTOP/Robot-Agent-Console.desktop" "$TASK2_PROJECT/tools_v8/start_console.sh"
gio set "$TASK2_DESKTOP/Robot-Agent-Console.desktop" metadata::trusted true 2>/dev/null || true
printf '%s\n' "$TASK2_DESKTOP/Robot-Agent-Console.desktop"
