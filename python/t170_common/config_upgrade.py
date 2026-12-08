"""Three-way upgrades of shared defaults, with robot-local values preserved."""
from copy import deepcopy
import json
from pathlib import Path
import shutil

import yaml
from .config_workspace import atomic_write

MISSING = object()


def merge_defaults(old, local, new, conflicts, name):
    if isinstance(old, dict) and isinstance(local, dict) and isinstance(new, dict):
        result = {}
        for key in dict.fromkeys([*new, *local]):
            a, b, c = old.get(key, MISSING), local.get(key, MISSING), new.get(key, MISSING)
            target = name + '.' + str(key)
            if b is MISSING:
                if c is not MISSING:
                    result[key] = deepcopy(c)
            elif c is MISSING:
                if a is MISSING or b != a:
                    result[key] = deepcopy(b)
                    conflicts.append(target)
            elif a is MISSING:
                result[key] = deepcopy(b)
                if b != c:
                    conflicts.append(target)
            else:
                result[key] = merge_defaults(a, b, c, conflicts, target)
        return result
    if local == old:
        return deepcopy(new)
    if new != old and local != new:
        conflicts.append(name)
    return deepcopy(local)


def shared_baseline(source, version):
    for path in (source / 'share/config-template', source / 'share/config'):
        if (path / 'defaults/factory_baseline.yaml').is_file():
            return {str(p.relative_to(path)): p.read_text() for folder in ('defaults','robot_models','sites')
                    for p in (path / folder).rglob('*') if p.is_file() and
                    p.suffix in ('.yaml','.yml','.json','.urdf')}
    file = Path(__file__).with_name('upgrade_baselines') / (version + '.json')
    return json.loads(file.read_text())['files'] if file.is_file() else {}


def update_shared(root, templates, baseline):
    changes, conflicts = [], []
    for folder in ('defaults','robot_models','sites'):
        for new in sorted((templates / folder).rglob('*')):
            if not new.is_file():
                continue
            if new.name.startswith('.') or '__pycache__' in new.parts:
                continue
            relative = new.relative_to(templates)
            target = root / 'config' / relative
            if not target.resolve().is_relative_to(root):
                raise ValueError('共用配置路径超出工作区')
            before = target.read_bytes() if target.is_file() else None
            if before is None and new.name == 'maintenance_workcells.yaml':
                continue # migrate_catalog must infer selection from the old stations.
            old = baseline.get(str(relative))
            if before is None:
                target.parent.mkdir(parents=True, exist_ok=True)
                shutil.copy2(new, target)
            elif old is not None:
                if new.suffix in ('.yaml','.yml'):
                    local = yaml.safe_load(before)
                    merged = merge_defaults(yaml.safe_load(old), local,
                                            yaml.safe_load(new.read_text()), conflicts, str(relative))
                    if merged != local:
                        atomic_write(target, yaml.safe_dump(merged, sort_keys=False, allow_unicode=True))
                elif before == old.encode() and before != new.read_bytes():
                    shutil.copy2(new, target)
            if before != target.read_bytes():
                changes.append('config/' + str(relative))
    return changes, conflicts


def fill_missing_quick_fields(root, templates, robot):
    target = root / 'config/robots' / robot / 'quick_params.yaml'
    reference = templates / 'robots/TH-T170C-0124/quick_params.yaml'
    local, defaults = yaml.safe_load(target.read_text()), yaml.safe_load(reference.read_text())
    # Newly introduced row3/6 controls must inherit the receiving robot's own
    # ordinary placement pose, not the reference robot's tuned orientation.
    if 'near_rpy_deg' not in local.get('tray2_place', {}) and 'near_rpy_deg' in defaults.get('tray2_place', {}):
        manifest = root / 'config/deployments' / (robot + '.yaml')
        if manifest.is_file():
            for name in yaml.safe_load(manifest.read_text())['layers']:
                layer_path = (root / name).resolve()
                if not layer_path.is_relative_to(root.resolve()):
                    raise ValueError('档案参数路径超出工作区')
                layer = yaml.safe_load(layer_path.read_text()) or {}
                rpy = layer.get('tray2_place', {}).get('rpy_deg')
                if isinstance(rpy, dict) and all(side in rpy for side in ('left', 'right')):
                    defaults['tray2_place']['near_rpy_deg'] = deepcopy(rpy)
    def add(dst, src):
        for key, value in src.items():
            if key not in dst:
                dst[key] = deepcopy(value)
            elif isinstance(value, dict) and isinstance(dst[key], dict):
                add(dst[key], value)
    updated = deepcopy(local)
    add(updated, defaults)
    if updated != local:
        atomic_write(target, yaml.safe_dump(updated, sort_keys=False, allow_unicode=True))
    return updated != local


def check_profile(root, manifest, expected=None):
    robot = manifest['robot_id']
    if expected and robot != expected:
        raise ValueError(f'机器人编号不匹配：要求 {expected}，旧配置选择的是 {robot}')
    names = [*manifest['layers'], *manifest['files'].values(), manifest['calibration_directory']]
    for name in names:
        for part in Path(name).parts:
            if part.startswith('TH-T170C-') and part != robot:
                raise ValueError('档案引用其他机器人的配置：' + name)
    identity = yaml.safe_load((root / 'config/robots' / robot / 'identity.yaml').read_text())
    if identity['chassis']['sequence_number'] != robot:
        raise ValueError('旧配置的身份文件与选中档案不一致')
    return robot


def remove_foreign_profiles(root, robot):
    removed = []
    for folder in ('robots','calibration','deployments'):
        directory = root / 'config' / folder
        for path in directory.iterdir():
            if path.stem.startswith('TH-T170C-') and path.stem != robot:
                removed.append(str(path.relative_to(root)))
                if path.is_dir():
                    shutil.rmtree(path)
                else:
                    path.unlink()
    return removed
