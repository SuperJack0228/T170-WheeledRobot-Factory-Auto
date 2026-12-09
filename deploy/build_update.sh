#!/bin/bash
# Build an internal, pristine update without a version bump, tag, TGZ or upload.
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ "$(uname -s)" != Linux ]]; then echo '请在 120 等兼容 Linux 主机上构建更新。' >&2; exit 2; fi
[[ -f "$root/CMakeLists.txt" ]] || { echo '需要完整源码目录，不能从运行包编译。' >&2; exit 2; }
build="${T170_UPDATE_BUILD_DIR:-$root/build_robot}"
python_bin="${T170_PYTHON:-python3}"
cmake -S "$root" -B "$build" -DCMAKE_BUILD_TYPE=Release \
  -DT170_SERVO_TESTS_ONLY=OFF -DT170_ARM_SDK_CHECK_ONLY=OFF "$@"
cmake --build "$build" --parallel "${T170_BUILD_JOBS:-3}"
mkdir -p -- "$build/updates"
stage="$(mktemp -d "$build/updates/.stage.XXXXXXXX")"
trap 'rm -rf -- "$stage"' EXIT
cmake --install "$build" --prefix "$stage"
"$python_bin" "$root/packaging/check_runtime.py" "$stage" "$root" "$build/environment.lock.json"
cp -- "$build/environment.lock.json" "$stage/environment.lock.json"
update_id="$("$python_bin" - "$stage" "$root" <<'PY'
from datetime import datetime
import json,subprocess,sys,uuid
from pathlib import Path
stage,source=map(Path,sys.argv[1:])
path=stage/'release.json';doc=json.loads(path.read_text())
identity=datetime.now().strftime('%Y%m%d-%H%M%S')+'-'+uuid.uuid4().hex[:4]
status=subprocess.run(['git','-C',str(source),'status','--porcelain'],capture_output=True,text=True)
doc.update(internal_update=True,update_id=identity,source_dirty=bool(status.stdout.strip()) if status.returncode==0 else None)
path.write_text(json.dumps(doc,indent=2,sort_keys=True)+'\n')
print(identity)
PY
)"
"$python_bin" "$root/tools/verify_runtime.py" "$stage" --create
"$python_bin" "$root/tools/verify_runtime.py" "$stage" --native
destination="$build/updates/t170-update-$update_id"
[[ ! -e "$destination" ]] || { echo "更新目录已存在：$destination" >&2; exit 2; }
mv -- "$stage" "$destination"
echo "内部更新构建完成：$destination"
echo '保持此目录未建档，用 rsync 分发；接收机运行 receive_update.sh 导入自己的旧配置。'
echo '没有修改版本号、建立标签、发布 GitHub Release 或启动机器人。'
