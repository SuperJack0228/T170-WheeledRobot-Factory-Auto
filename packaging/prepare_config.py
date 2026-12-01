#!/usr/bin/env python3
"""Create pristine templates; never ship the build robot's active profile."""
from pathlib import Path
import re
import shutil
import sys


def prepare(source, destination):
    source, destination = Path(source).resolve(), Path(destination).resolve()
    if destination == source or destination in source.parents or source in destination.parents:
        raise ValueError('模板输出不能覆盖源码配置')
    if destination.exists():
        shutil.rmtree(destination)
    shutil.copytree(source, destination, ignore=shutil.ignore_patterns(
        'tasks', '*_before_*', '.web-token', '.fleet-tokens.yaml', 'fleet.yaml',
        '__pycache__', '*.pyc', '.DS_Store'))
    reference = 'TH-T170C-0124'
    for folder in ('robots', 'calibration', 'deployments'):
        for child in (destination / folder).iterdir():
            if child.stem != reference:
                if child.is_dir():
                    shutil.rmtree(child)
                else:
                    child.unlink()
    (destination / 'deployment.yaml').write_text('manifest: null\n')
    for path in (destination / 'sites').glob('*/maintenance_workcells.yaml'):
        path.write_text(re.sub(r'^selected_group:\s*\d+\s*$', 'selected_group: 1',
                               path.read_text(), flags=re.MULTILINE))


if __name__ == '__main__':
    prepare(*sys.argv[1:])
