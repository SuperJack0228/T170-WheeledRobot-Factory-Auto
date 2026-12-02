#!/usr/bin/env python3
"""Verify a pristine release directory without starting hardware."""
import argparse
import json
from pathlib import Path
import sys
import subprocess

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'python'))
from t170_common.runtime_package import create, verify, native_dependencies


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', nargs='?', type=Path, default=ROOT)
    parser.add_argument('--create', action='store_true', help='构建机生成通用运行目录清单')
    parser.add_argument('--native', action='store_true', help='检查本机动态库和未解析符号')
    args = parser.parse_args()
    try:
        result = create(args.directory)['release'] if args.create else verify(args.directory)
        if args.native:
            native_dependencies(args.directory)
        print(json.dumps(dict(verified=True, **result), ensure_ascii=False))
        return 0
    except (OSError, ValueError, KeyError, subprocess.SubprocessError) as error:
        print(str(error), file=sys.stderr)
        return 2


if __name__ == '__main__':
    raise SystemExit(main())
