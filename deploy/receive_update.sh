#!/bin/bash
# Run on the receiving robot after rsync. Does not start devices.
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
python_bin="${T170_PYTHON:-python3}"
has_robot=0
has_source=0
for option in "$@"; do
  case "$option" in
    --robot-id|--robot-id=*) has_robot=1 ;;
    --from-workspace|--from-workspace=*) has_source=1 ;;
  esac
done
if [[ "$has_robot" != 1 || "$has_source" != 1 ]]; then
  echo '用法：./deploy/receive_update.sh --robot-id 124 --from-workspace /本机旧配置根目录' >&2
  exit 2
fi
"$python_bin" "$root/tools/verify_runtime.py" "$root" --native
# Avoid an inherited source/runtime override selecting another workspace.
unset T170_WORKSPACE T170_ROOT T170_RUNTIME_DIR T170_CONFIG_DIR T170_DEPLOYMENT T170_BINARY_ROOT
exec "$python_bin" "$root/tools/upgrade_robot.py" --workspace "$root" "$@"
