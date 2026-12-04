# V1.2.0 构建、发布与部署

V1.2.0 用于开始稳定部署。版本由 `packaging/VERSION` 统一管理，发布说明位于 `packaging/RELEASE_NOTES_1.2.0.md`。以下按 Mac 提交、120 构建和其他机器人接收的顺序执行。

## 1. 提交并建立版本标签

在 Mac 的项目目录执行。本轮检查结束时，准备改动仍在本地，标签与 GitHub Release 尚未创建。

```bash
git status --short
git diff --stat
git add README.md docs/README.md docs/deployment/V1_QUICK_START.md \
  docs/deployment/V1_2_0_RELEASE.md docs/validation/v1_2_0_20261204 \
  packaging cmake/T170Packaging.cmake python/t170_common/runtime_package.py \
  tests/runtime_package_test.py tests/release_layout_test.py tests/dispatch_decision_flow_test.cpp \
  tests/deployment_test.py tests/factory_entrypoints_test.py
git commit -m "Prepare T170 Factory v1.2.0 release"
git tag -a v1.2.0 -m "T170 Factory v1.2.0"
git push origin deployment1117
git push origin v1.2.0
```

发布后保留该标签，不将新改动移动到同一标签上。后续开发继续使用 `deployment1117`；源码调试仍可直接拉取并运行 `deploy/update_dev.sh`。

## 2. 在 120 构建一次

使用现场已验证的 SDK 和视觉环境。调度 SDK 只要求 `1.13.0` 主版本匹配，不要求后缀一致。`1.13.0-1`、`1.13.0+20261204`、`1.13.0~20261204` 和 `1.13.0.20261204` 均匹配；Debian epoch 如 `1:1.13.0-1` 同样接受。`1.12.0`、`1.13.1`、`1.14.0` 不自动视为同一接口版本。

```bash
conda activate human_interaction_env
dpkg-query -W ti5-jindi-faactory-robot-client
git clone --branch v1.2.0 --single-branch \
  git@github.com:SuperJack0228/T170-WheeledRobot-Factory-Auto.git \
  "$HOME/t170-build-v1.2.0"
cd "$HOME/t170-build-v1.2.0"
./packaging/build_release.sh
```

不必为了相同主版本的后缀区别升级 SDK。版本不匹配时，安装现场对应的 1.13.0 配套头文件和动态库；若 apt 源已提供合适版本，可使用 `sudo apt update`、`sudo apt install --only-upgrade ti5-jindi-faactory-robot-client`。

构建脚本要求干净工作区和 `v1.2.0` 标签，不启动机器人、不连接调度、不自动上传。它编译 Release、检查 SDK 和动态依赖、生成清单，并重新解压实际压缩包验证内容。产物为：

```text
build_release/packages/t170-factory-1.2.0.tar.gz
build_release/packages/t170-factory-1.2.0.tar.gz.sha256
build_release/runtime/t170-factory-1.2.0/
```

`runtime/` 下的目录用于分发，保持未建档状态。操作系统和 CPU 架构保存在包内 `release.json`，仍会检查；本次文件名只省略了这些信息。若同版本重新构建，使用新的构建目录，例如 `T170_RELEASE_BUILD_DIR="$HOME/t170-build-output-v1.2.0" ./packaging/build_release.sh`，避免覆盖已有交付物。

## 3. 确认实际运行包

在 120 解压一份实际构建的包，导入 **120 自己** 当前运行目录的配置。下方旧目录按现场实际路径替换。

```bash
mkdir -p "$HOME/t170/validation-v1.2.0"
tar -xzf build_release/packages/t170-factory-1.2.0.tar.gz \
  -C "$HOME/t170/validation-v1.2.0"
cd "$HOME/t170/validation-v1.2.0/t170-factory-1.2.0"
./deploy/receive_update.sh --robot-id 120 \
  --from-workspace /home/ti5robot/120当前运行目录
./deploy/run_maintenance.sh
```

另开终端在同一目录执行 `./deploy/run_web.sh`。确认本机编号、参数和抓放流程，随后进入调度。此步骤确认交付包与已测源码一致；不向用于分发的 `runtime/` 目录写入单机档案。

## 4. 发布 GitHub Release

在 GitHub 仓库 Releases 页面选择 `v1.2.0`，标题填写 `T170 Factory v1.2.0`，正文复制 `packaging/RELEASE_NOTES_1.2.0.md`，上传上面的 TGZ 和 SHA256 两个文件即可。

已安装并登录 GitHub CLI 时，也可回到构建源码目录执行：

```bash
gh release create v1.2.0 \
  build_release/packages/t170-factory-1.2.0.tar.gz \
  build_release/packages/t170-factory-1.2.0.tar.gz.sha256 \
  --repo SuperJack0228/T170-WheeledRobot-Factory-Auto \
  --title "T170 Factory v1.2.0" \
  --notes-file packaging/RELEASE_NOTES_1.2.0.md
```

无需另外创建 GitHub Packages 或 apt 仓库。

## 5. 更新其他机器人

停止接收机器人的主程序与网页。在 120 上传输通用运行目录，以 124 为例：

```bash
T170_RUNTIME="$HOME/t170-build-v1.2.0/build_release/runtime/t170-factory-1.2.0"
ssh ti5robot@192.168.113.124 'mkdir -p "$HOME/t170/releases/t170-factory-1.2.0"'
rsync -a --partial --progress "$T170_RUNTIME/" \
  ti5robot@192.168.113.124:t170/releases/t170-factory-1.2.0/
```

在 124 执行，旧目录必须属于 **124 本机**：

```bash
cd "$HOME/t170/releases/t170-factory-1.2.0"
./deploy/receive_update.sh --robot-id 124 \
  --from-workspace /home/ti5robot/124当前运行目录
./deploy/run_maintenance.sh
```

接收脚本校验文件、架构、SDK 和动态依赖，导入本机身份、机型、相机、快捷参数、手眼、任务标定与令牌。共享配置按模板合并，本机修改保留。No.124 原有特殊相机方向保留；新机器人默认左图不转、右图转 180°。

其他机器人只需替换 IP、编号和本机旧目录，不再编译。也可下载 Release 的 TGZ／SHA256，执行 `sha256sum -c t170-factory-1.2.0.tar.gz.sha256` 后解压，接收步骤相同。旧目录保留以便回退。

全新机器人解压后先执行 `./deploy/setup_robot.sh TH-T170C-0125 --model 3 --head-serial 本机SN --left-serial 本机SN --right-serial 本机SN`，再启动维护和网页；5 kg 使用 `--model 5`。参数在包内 `config/robots/本机编号/quick_params.yaml`，标定在 `config/calibration/本机编号/`。日常操作见 [快速指南](V1_QUICK_START.md)。
