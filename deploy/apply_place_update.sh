#!/bin/bash
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
exec "${T170_PYTHON:-python3}" "$root/tools/apply_place_update.py" "$@"
