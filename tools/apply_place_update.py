#!/usr/bin/env python3
"""Extend this robot's quick parameters without importing another robot's config."""
import argparse
from datetime import datetime
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import uuid
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'python'))
from t170_common.config_workspace import ConfigWorkspace, atomic_write, workspace_root
from t170_common.deployment import resolve


def update(root, ratio=.35, checker=None):
    if not 0 <= ratio <= 1:
        raise ValueError('松爪闭合比例必须在 [0,1] 内')
    root = Path(root).resolve()
    workspace = ConfigWorkspace(root, checker)
    with workspace.locked():
        manifest, deployment = workspace.manifest()
        path = workspace.source_file('motion')
        previous = path.read_text()
        with tempfile.TemporaryDirectory(prefix='t170-place-parameters-') as directory:
            runtime = Path(directory) / 'runtime'
            resolve(root, manifest, runtime)
            snapshot = runtime / 'config_snapshot.yaml'
            result = subprocess.run([workspace.checker(), str(runtime / 'config/effective_params.yaml'),
                                     str(snapshot)], capture_output=True, text=True, timeout=30,
                                    env=dict(os.environ, T170_ROOT=str(runtime), T170_CONFIG_DIR=str(runtime/'config')))
            if result.returncode:
                raise ValueError((result.stderr or result.stdout).strip() or '当前配置校验失败')
            loaded = yaml.safe_load(snapshot.read_text())
        if 'place_release_close_ratio' not in loaded.get('conveyor', {}):
            raise ValueError('当前 t170_config_dump 还是旧版本，请先同步本次编译的两个可执行程序')
        data = yaml.safe_load(previous)
        placement = data.setdefault('tray2_place', {})
        if 'near_rpy_deg' not in placement:
            # Derive from this robot's effective row3/6 orientation. Do not use
            # No.120 defaults or overwrite an already tuned near-row attitude.
            near = {}
            for side in ('left', 'right'):
                value = loaded['tray2_place'][side + '_row_rpy_deg'][0]
                near[side] = [value['rx'], value['ry'], value['rz']]
            placement['near_rpy_deg'] = near
        for belt in ('conveyor', 'conveyor2'):
            data.setdefault(belt, {})['place_release_close_ratio'] = ratio
        if data == yaml.safe_load(previous):
            return dict(ok=True, changed=False, robot_id=deployment['robot_id'], path=str(path))
        backup = path.with_name('quick_params_before_place_' + datetime.now().strftime('%Y%m%d_%H%M%S') +
                                '_' + uuid.uuid4().hex[:6] + '.yaml')
        atomic_write(backup, previous)
        result = workspace._save('motion', yaml.safe_dump(data, sort_keys=False, allow_unicode=True), None)
        result.update(changed=True, robot_id=deployment['robot_id'], backup=str(backup),
                      note='已保存并校验，下次启动加载；本次不连接或控制机器人')
        return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path)
    parser.add_argument('--ratio', type=float, default=.35)
    args = parser.parse_args()
    try:
        print(json.dumps(update(args.root or workspace_root(), args.ratio), ensure_ascii=False, indent=2))
        return 0
    except (OSError, ValueError, KeyError, subprocess.SubprocessError, yaml.YAMLError) as error:
        print(str(error), file=sys.stderr)
        return 2


if __name__ == '__main__':
    raise SystemExit(main())
