#!/bin/bash
# Explicit standalone motion; never starts the maintenance/production service.
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
command -v pgrep >/dev/null || { echo '需要 pgrep 检查主程序是否已停止。' >&2; exit 2; }
if pgrep -x t170_factory >/dev/null 2>&1; then
  echo '请先停止 t170_factory 主程序，再执行首次动腰，避免两个进程同时控制腰部。' >&2
  exit 2
fi
binary=""
for candidate in "$root/bin" "$root/build_robot" "$root/build_release"; do
  if [[ -x "$candidate/t170_waist_bootstrap" ]]; then binary="$candidate/t170_waist_bootstrap"; break; fi
done
if [[ -z "$binary" ]]; then echo '缺少 t170_waist_bootstrap，请更新运行包，或构建此目标。' >&2; exit 2; fi
export LD_LIBRARY_PATH="$root/lib:/opt/ti5-device-sdk/lib:/opt/ti5-motor-codec/lib:/opt/ti5-serial/lib:/opt/ti5-can-mini/lib:/opt/ti5-rohand-codec/lib:/opt/ti5-dex1-codec/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
if [[ -f "$root/release.json" ]]; then log_dir="${T170_LOG_DIR:-${XDG_STATE_HOME:-$HOME/.local/state}/t170/logs/$(date +%Y%m%d)}";
else log_dir="${T170_LOG_DIR:-$root/field_logs/$(date +%Y%m%d)}"; fi
mkdir -p -- "$log_dir"
exec > >(tee -a -- "$log_dir/first_waist_$(date +%H%M%S).log") 2>&1
exec "$binary" --log "$log_dir/first_waist_$(date +%H%M%S).csv" "$@"
