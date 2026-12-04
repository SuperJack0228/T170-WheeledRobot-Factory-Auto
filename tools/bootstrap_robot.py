#!/usr/bin/env python3
"""Install the company APT source, enumerate cameras and create a robot profile."""
import argparse
from datetime import datetime
import importlib
import json
import os
from pathlib import Path
import platform
import re
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'python'))
from t170_common.runtime_package import sdk_release


def install_sdks(root=ROOT):
    if platform.system() != 'Linux' or platform.machine() not in ('aarch64', 'arm64'):
        raise ValueError('公司软件源用于 Linux ARM64 机器人，请在机器人上执行；扫描可单独用 --scan-only')
    apt = root / 'deploy/apt'
    source, key = apt / 'linux-apt-repo.list', apt / 'linux-apt-repo.gpg'
    if not source.is_file() or not key.is_file():
        raise ValueError('缺少 deploy/apt 中的软件源或公钥，请更新源码/运行包')
    packages = [s.strip() for s in (apt / 'sdk_packages.txt').read_text().splitlines()
                if s.strip() and not s.lstrip().startswith('#')]
    if not packages or any(not re.fullmatch(r'ti5-[a-z0-9-]+', p) for p in packages):
        raise ValueError('SDK 包清单无效')
    admin = [] if os.geteuid() == 0 else ['sudo']
    # Back up only these two managed files, never copy unrelated APT keys/config.
    for origin, destination in ((key, Path('/usr/share/keyrings/linux-apt-repo.gpg')),
                                (source, Path('/etc/apt/sources.list.d/linux-apt-repo.list'))):
        if destination.is_file() and destination.read_bytes() != origin.read_bytes():
            backup = str(destination) + '.t170-' + datetime.now().strftime('%Y%m%d-%H%M%S')
            subprocess.run(admin + ['cp', '-p', str(destination), backup], check=True)
        subprocess.run(admin + ['install', '-D', '-m', '0644', str(origin), str(destination)], check=True)
    subprocess.run(admin + ['apt-get', 'update'], check=True)
    requirement_path = root / 'runtime_requirements.json'
    if not requirement_path.is_file():
        requirement_path = root / 'packaging/runtime_requirements.json'
    requirements = json.loads(requirement_path.read_text())['deb_packages']
    requested = []
    for package in packages:
        if package not in requirements:
            requested.append(package)
            continue
        result = subprocess.run(['apt-cache', 'madison', package], check=True, capture_output=True, text=True)
        versions = [line.split('|')[1].strip() for line in result.stdout.splitlines() if line.count('|') >= 2]
        matching = next((v for v in versions if sdk_release(v) == sdk_release(requirements[package])), None)
        if not matching:
            raise ValueError(f'APT 源没有 {package} {requirements[package]} 对应版本，未安装不匹配的 SDK')
        requested.append(package + '=' + matching)
    subprocess.run(admin + ['apt-get', 'install', '-y', *requested], check=True)
    subprocess.run(admin + ['ldconfig'], check=True)
    print('公司软件源、公钥和 SDK 安装完成。')


def scan_cameras():
    try:
        rs = importlib.import_module('pyrealsense2')
    except ImportError as error:
        raise ValueError('当前 Python 没有 pyrealsense2，请先激活 human_interaction_env，或设置 T170_PYTHON') from error
    devices = []
    context = rs.context()
    for device in context.query_devices():
        def info(name):
            field = getattr(rs.camera_info, name)
            return device.get_info(field) if device.supports(field) else ''
        serial = info('serial_number')
        if serial:
            devices.append(dict(serial=serial, name=info('name'), usb=info('usb_type_descriptor'),
                                port=info('physical_port')))
    # Serial order is for display only: never infer left/right from enumeration.
    return sorted(devices, key=lambda value: value['serial'])


def robot_id(value):
    value = value.strip()
    if re.fullmatch(r'\d{1,8}', value):
        value = 'TH-T170C-' + value.zfill(4)
    if not re.fullmatch(r'TH-T170C-\d{4,8}', value):
        raise ValueError('机器人编号示例：125 或 TH-T170C-0125')
    return value


def select_cameras(devices, provided=None, prompt=input):
    if len(devices) < 3:
        raise ValueError(f'只扫描到 {len(devices)} 台相机，需要头部和左右手三台；检查连接后重试')
    selected, used = {}, set()
    provided = provided or {}
    for role, label in (('head', '头相机'), ('left', '左手相机'), ('right', '右手相机')):
        available = [d for d in devices if d['serial'] not in used]
        value = provided.get(role, '')
        if not value and role == 'head':
            heads = [d for d in available if 'D435' in d['name'].upper()]
            if len(heads) == 1:
                value = heads[0]['serial']
                print(f"自动识别头相机：{value}")
        if not value and role == 'right' and len(available) == 1:
            value = available[0]['serial']
            print(f'剩余相机指定为右手：{value}')
        while not value:
            answer = prompt(f'{label}：输入上表序号或 SN > ').strip()
            if answer.isdigit() and 1 <= int(answer) <= len(devices):
                answer = devices[int(answer)-1]['serial']
            if answer not in {d['serial'] for d in available}:
                print('该 SN 不存在或已分配，请重新输入。')
            else:
                value = answer
        if value not in {d['serial'] for d in available}:
            raise ValueError(f'{label} SN 不存在或重复：{value}')
        selected[role] = value
        used.add(value)
    return selected


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--skip-sdk', action='store_true', help='环境已配好，只扫描和建档')
    parser.add_argument('--scan-only', action='store_true', help='只列相机，不安装、不建档')
    parser.add_argument('--robot-id', default='')
    parser.add_argument('--model', choices=('3', '5'))
    parser.add_argument('--head-serial', default='')
    parser.add_argument('--left-serial', default='')
    parser.add_argument('--right-serial', default='')
    parser.add_argument('--workspace', type=Path)
    args = parser.parse_args(argv)
    try:
        if not args.skip_sdk and not args.scan_only:
            install_sdks()
        devices = scan_cameras()
        print('\n序号  相机型号 / SN / USB / 物理端口')
        for index, d in enumerate(devices, 1):
            print(f"{index}. {d['name']}  SN={d['serial']}  USB={d['usb']}  {d['port']}")
        if args.scan_only:
            return 0
        identity = robot_id(args.robot_id or input('机器人编号（如 125）> '))
        model = args.model
        while model not in ('3', '5'):
            model = input('型号 3 kg / 5 kg [3] > ').strip() or '3'
        root = (args.workspace or ROOT).resolve()
        if (root / 'config/deployments' / (identity + '.yaml')).exists():
            print(f'{identity} 已有档案，保持本机参数、SN 和标定；本脚本仅用于首次建档。')
            return 0
        cameras = select_cameras(devices, dict(head=args.head_serial, left=args.left_serial, right=args.right_serial))
        command = [sys.executable, str(ROOT / 'tools/setup_robot.py'), identity, '--model', model,
                   '--workspace', str(root)]
        for role in ('head', 'left', 'right'):
            command.extend(['--' + role + '-serial', cameras[role]])
        subprocess.run(command, check=True)
        print(f'\n建档完成：{identity} / {model} kg；左图不旋转，右图旋转 180°。')
        print('新机腰部仍在出厂低位时，停止主程序后执行 ./deploy/first_waist.sh')
        print('随后执行 ./deploy/run_maintenance.sh；另开终端执行 ./deploy/run_web.sh')
        return 0
    except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as error:
        print('部署未完成：' + str(error), file=sys.stderr)
        return 2
    except (EOFError, KeyboardInterrupt):
        print('\n已取消；未启动机器人运动。', file=sys.stderr)
        return 130


if __name__ == '__main__':
    raise SystemExit(main())
