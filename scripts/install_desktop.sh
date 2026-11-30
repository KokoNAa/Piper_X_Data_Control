#!/usr/bin/env bash
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
dest="${XDG_DATA_HOME:-$HOME/.local/share}/applications"
mkdir -p "$dest"
entry="$dest/piperx-data-control.desktop"
cat > "$entry" <<EOF
[Desktop Entry]
Type=Application
Name=PiPER-X 数据采集工作台
Exec=/usr/bin/bash "$root/piperx" open
Terminal=true
Categories=Science;Robotics;
EOF
desktop="$(xdg-user-dir DESKTOP 2>/dev/null || true)"
if [[ -n "$desktop" && "$desktop" != "$HOME" && -d "$desktop" ]]; then
    install -m 0755 "$entry" "$desktop/piperx-data-control.desktop"
fi
