"""Checksummed pristine runtime directories for release and rsync delivery."""
import hashlib
import json
import os
from pathlib import Path
import platform
import re
import subprocess

MANIFEST = 'runtime_files.json'


def sdk_release(version):
    """Extract major.minor.patch, ignoring Debian epoch and build suffixes."""
    match = re.fullmatch(r'(?:[0-9]+:)?([0-9]+)\.([0-9]+)\.([0-9]+)(?:[-+~.][0-9A-Za-z.+~:-]+)?', version)
    return tuple(map(int, match.groups())) if match else None


def validate_sdk_requirements(root):
    """Validate native SDK packages without loading libraries or touching devices.

    Inline SDK fields can link against an older serializer without undefined
    symbols, so ldd -r alone cannot establish the digital-twin contract.
    Old packages without an explicit requirements file retain their old checks.
    """
    path = Path(root) / 'runtime_requirements.json'
    if not path.is_file():
        return {}
    document = json.loads(path.read_text())
    packages = document.get('deb_packages')
    version_match = document.get('deb_version_match', 'minimum')
    if (document.get('schema_version') != 1 or not isinstance(packages, dict) or not packages
            or version_match not in ('minimum', 'release')):
        raise ValueError('运行依赖声明无效: ' + str(path))
    installed = {}
    for package, required in packages.items():
        if (not isinstance(package, str) or not package or package.startswith('-')
                or not isinstance(required, str) or not required
                or (version_match == 'release' and sdk_release(required) is None)):
            raise ValueError('运行依赖声明中的包名或版本无效')
        requirement = required + '（忽略构建后缀）' if version_match == 'release' else '>= ' + required
        try:
            result = subprocess.run(['dpkg-query', '-W', '-f=${Status}\t${Version}', package],
                                    capture_output=True, text=True, timeout=10)
            status, separator, version = result.stdout.strip().partition('\t')
            if result.returncode or status != 'install ok installed' or not separator or not version:
                raise ValueError(f'需要安装 {package} {requirement}，当前未确认完整安装')
            if version_match == 'release':
                compatible = sdk_release(version) == sdk_release(required)
            else:
                # Preserve the minimum-version policy declared by older packages.
                comparison = subprocess.run(['dpkg', '--compare-versions', version, 'ge', required],
                                            capture_output=True, text=True, timeout=10)
                compatible = comparison.returncode == 0
            if not compatible:
                raise ValueError(f'{package} 版本不兼容：当前 {version}，本运行包要求 {requirement}；请配套更新 SDK 头文件和动态库')
        except (OSError, subprocess.TimeoutExpired) as error:
            raise ValueError(f'无法检查 {package} 的安装版本: {error}') from error
        installed[package] = version
    return installed


def digest(path):
    h = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            h.update(block)
    return h.hexdigest()


def files(root):
    return {str(path.relative_to(root)): path for path in root.rglob('*')
            if path.is_file() and path != root / MANIFEST and '__pycache__' not in path.parts
            and not path.name.endswith('.pyc') and path.name != '.t170-config.lock'}


def pristine(root):
    selector = root / 'config/deployment.yaml'
    if selector.read_text().strip() != 'manifest: null':
        raise ValueError('仅分发未建档的通用目录；不能复制 120 正在使用的运行目录')
    if any((root / 'config').rglob('.web-token')) or any((root / 'config').rglob('.fleet-tokens.yaml')):
        raise ValueError('通用运行目录包含本机访问令牌')
    for folder in ('robots','deployments','calibration'):
        for path in (root / 'config' / folder).iterdir():
            if path.stem.startswith('TH-T170C-') and path.stem != 'TH-T170C-0124':
                raise ValueError('通用目录包含构建机器人的档案: ' + str(path))
    if list((root / 'config/calibration').glob('*/tasks/*/*.yaml')):
        raise ValueError('通用目录包含本机任务标定')


def create(root):
    root = Path(root).resolve()
    pristine(root)
    release = json.loads((root / 'release.json').read_text())
    entries = {}
    for name, path in files(root).items():
        if path.is_symlink():
            raise ValueError('通用目录不接受资源软链接: ' + name)
        entries[name] = dict(sha256=digest(path), size=path.stat().st_size,
                             executable=bool(path.stat().st_mode & 0o111))
    document = dict(schema_version=1, release=release, files=entries)
    (root / MANIFEST).write_text(json.dumps(document, sort_keys=True, indent=2) + '\n')
    return document


def verify(root, check_platform=True):
    root = Path(root).resolve()
    document = json.loads((root / MANIFEST).read_text())
    if document.get('schema_version') != 1:
        raise ValueError('运行文件清单版本无效')
    release = json.loads((root / 'release.json').read_text())
    if release != document['release']:
        raise ValueError('release.json 与运行清单不一致')
    if check_platform:
        aliases = {'arm64':'aarch64','AMD64':'x86_64'}
        arch = lambda value: aliases.get(value, value)
        if release.get('system') != platform.system() or arch(release.get('architecture')) != arch(platform.machine()):
            raise ValueError('运行包系统/架构与本机不匹配')
    pristine(root)
    actual = files(root)
    if set(actual) != set(document['files']):
        raise ValueError('运行目录缺少文件或含额外文件，请完成 rsync 后重试')
    for name, info in document['files'].items():
        path = actual[name]
        if (path.is_symlink() or path.stat().st_size != info['size'] or digest(path) != info['sha256']
                or bool(path.stat().st_mode & 0o111) != info['executable']):
            raise ValueError('运行文件校验失败: ' + name)
    return release


def native_dependencies(root):
    root = Path(root).resolve()
    if platform.system() != 'Linux':
        raise ValueError('机器人依赖检查需要在 Linux 执行')
    validate_sdk_requirements(root)
    environment = dict(os.environ, LD_LIBRARY_PATH=str(root / 'lib') +
                       (':' + os.environ['LD_LIBRARY_PATH'] if os.environ.get('LD_LIBRARY_PATH') else ''))
    names = ['t170_factory', 't170_config_dump']
    if (root / 'bin/t170_waist_bootstrap').is_file():
        names.append('t170_waist_bootstrap')
    for name in names:
        result = subprocess.run(['ldd','-r',str(root/'bin'/name)], env=environment,
                                text=True, capture_output=True, timeout=30)
        output = result.stdout + result.stderr
        if result.returncode or 'not found' in output or 'undefined symbol' in output:
            raise ValueError('运行依赖不兼容，请检查调度 SDK 与视觉环境:\n' + output)
