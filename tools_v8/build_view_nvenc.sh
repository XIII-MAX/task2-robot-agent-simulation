#!/usr/bin/env bash
# Build the optional ATLAS camera encoder with the system's FFmpeg headers.
set -euo pipefail

project="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
output="${1:-$project/../runtime/atlas-view-nvenc.so}"
mkdir -p -- "$(dirname -- "$output")"
temp="$(mktemp -- "$output.XXXXXX")"
trap 'rm -f -- "$temp"' EXIT
flags="$(pkg-config --cflags --libs libavcodec libavutil)"
read -r -a flags <<< "$flags"
"${CC:-cc}" -O2 -Wall -Wextra -shared -fPIC -o "$temp" "$project/tools_v8/view_nvenc.c" "${flags[@]}"
chmod 0644 "$temp"
mv -f -- "$temp" "$output"
printf '%s\n' "$output"
