#!/bin/bash
# Native Linux release build; never starts devices or publishes an artifact.
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ "$(uname -s)" != Linux ]]; then echo '运行包必须在目标兼容 Linux 环境构建；Mac 仅运行离线测试。' >&2; exit 2; fi
if [[ -n "$(git -C "$root" status --porcelain)" ]]; then echo '请先提交并冻结发布代码，工作区必须干净。' >&2; exit 2; fi
version="$(cat "$root/packaging/VERSION")"
tag="$(git -C "$root" describe --exact-match --tags HEAD 2>/dev/null || true)"
if [[ "$tag" != "v$version" ]]; then echo "请在当前提交建立版本标签 v$version。" >&2; exit 2; fi
build="${T170_RELEASE_BUILD_DIR:-$root/build_release}"
cmake -S "$root" -B "$build" -DCMAKE_BUILD_TYPE=Release -DT170_SERVO_TESTS_ONLY=OFF -DT170_ARM_SDK_CHECK_ONLY=OFF "$@"
cmake --build "$build" --parallel "${T170_BUILD_JOBS:-3}"
mkdir -p -- "$build"
# Check exactly this install, never libraries left over from a previous release.
stage="$(mktemp -d "$build/install-check.XXXXXX")"
archive_check=""
trap 'rm -rf -- "$stage"; if [[ -n "$archive_check" ]]; then rm -rf -- "$archive_check"; fi' EXIT
cmake --install "$build" --prefix "$stage"
"${T170_PYTHON:-python3}" "$root/packaging/check_runtime.py" "$stage" "$root" "$build/environment.lock.json"
cp -- "$build/environment.lock.json" "$stage/environment.lock.json"
"${T170_PYTHON:-python3}" "$root/tools/verify_runtime.py" "$stage" --create
cp -- "$stage/runtime_files.json" "$build/runtime_files.json"
runtime_name="$("${T170_PYTHON:-python3}" -c 'import json,sys;p=json.load(open(sys.argv[1]));print("t170-factory-"+p["version"]+"-"+p["system"]+"-"+p["architecture"])' "$stage/release.json")"
runtime="$build/runtime/$runtime_name"
if [[ -e "$runtime" ]]; then echo "通用运行目录已存在，不覆盖：$runtime" >&2; exit 2; fi
cpack --config "$build/CPackConfig.cmake" -G TGZ -C Release -B "$build/packages"
archive_check="$(mktemp -d "$build/archive-check.XXXXXX")"
tar -xzf "$build/packages/$runtime_name.tar.gz" -C "$archive_check"
"${T170_PYTHON:-python3}" "$root/tools/verify_runtime.py" "$archive_check/$runtime_name" --native
rm -rf -- "$archive_check"
archive_check=""
mkdir -p -- "$build/runtime"
mv -- "$stage" "$runtime"
echo "运行包及 SHA256 位于 $build/packages"
echo "rsync 使用未建档通用目录：$runtime"
