# V1.1.3 构建、发布与机器人升级

## 当前状态

本版基于 `deployment1117` 的 `0e756d6` 收口。版本号为 1.1.3；只有将本批修改提交并建立 `v1.1.3` 标签后，发布构建脚本才会接受该提交。尚未创建标签、生成 Linux 运行包或发布 GitHub Release。

调度 SDK 最低要求为 **1.13.0**，需包含 `left_joint_angles`、`right_joint_angles`、`is_left_gripper_open`、`is_right_gripper_open` 及对应发送逻辑。构建机和接收机的头文件、动态库必须配套。包内 `runtime_requirements.json` 声明最低版本；构建、接收时先检查安装版本，再检查动态链接。

维护日志中的成功动作与调度联调分别验收。12 月 3 日上传的记录含 18 条成功技能结果，没有调度会话；数字孪生报文、动作级故障恢复和连续生产仍需以实际调度测试为准。

## 1. Mac 提交并冻结

在本仓库确认本批发布改动后提交，建立新标签；不移动已有标签。

```bash
git status --short
git diff --stat
git add README.md packaging cmake/T170Packaging.cmake \
  python/t170_common/runtime_package.py python/t170_common/installation.py tests/runtime_package_test.py \
  tests/release_layout_test.py docs/deployment/V1_QUICK_START.md \
  docs/deployment/V1_1_3_RELEASE.md docs/validation/v1_1_3_20261203
git commit -m "Prepare T170 Factory v1.1.3 release"
git tag -a v1.1.3 -m "T170 Factory v1.1.3"
git push origin deployment1117
git push origin v1.1.3
```

本批发布检查只调整版本、依赖校验、随包文档及回归测试，不修改现场运动算法或机器人参数。若仍需改代码，应先完成并重测，再对最终提交建立标签。

## 2. 在 120 构建一次

停止主程序和网页，激活与现场相同的环境，确认配套 SDK 已安装。需要更新时使用公司已有 APT 源：

```bash
conda activate human_interaction_env
sudo apt update
sudo apt install --only-upgrade ti5-jindi-faactory-robot-client
dpkg-query -W ti5-jindi-faactory-robot-client
```

确认版本至少为 1.13.0。若软件源尚未提供，先安装同事交付的配套 SDK；不要只替换头文件。

使用独立、未建档的构建源码目录：

```bash
git clone --branch v1.1.3 --single-branch \
  git@github.com:SuperJack0228/T170-WheeledRobot-Factory-Auto.git \
  "$HOME/t170-build-v1.1.3"
cd "$HOME/t170-build-v1.1.3"
./packaging/build_release.sh
```

脚本要求 Linux、干净源码和当前提交精确匹配标签；依次完成 Release 编译、安装目录依赖检查、SDK 版本检查、文件清单、TGZ／SHA256 生成，以及重新解压后的校验。不会启动机器人或上传文件。

ARM64 机器输出：

```text
build_release/packages/t170-factory-1.1.3-Linux-aarch64.tar.gz
build_release/packages/t170-factory-1.1.3-Linux-aarch64.tar.gz.sha256
build_release/runtime/t170-factory-1.1.3-Linux-aarch64/
```

以构建实际输出的系统和架构为准。最后一个目录用于 rsync，必须保持未建档，不在其中启动或调参。需要重复构建时使用新的空构建目录，例如 `T170_RELEASE_BUILD_DIR="$HOME/t170-build-v1.1.3-pass2" ./packaging/build_release.sh`，避免覆盖已有同名交付目录。

## 3. GitHub 发布

先用这次构建产物完成维护动作及调度联调；发布内容与实际验收范围保持一致。120 验证运行包时，解压到单独的验证目录，再导入它自己的旧配置。不要在用于分发的 `build_release/runtime/` 中建档：

```bash
mkdir -p "$HOME/t170/validation-v1.1.3"
tar -xzf build_release/packages/t170-factory-1.1.3-Linux-aarch64.tar.gz \
  -C "$HOME/t170/validation-v1.1.3"
cd "$HOME/t170/validation-v1.1.3/t170-factory-1.1.3-Linux-aarch64"
./deploy/receive_update.sh --robot-id 120 --from-workspace /home/ti5robot/T170-dev
./deploy/run_maintenance.sh
```

最后一项旧配置目录按 120 实际路径修改，网页在此验证目录另开终端执行 `./deploy/run_web.sh`。验证通过后回到构建源码目录发布。在 GitHub Releases 新建 `v1.1.3`，正文使用 `packaging/RELEASE_NOTES_1.1.3.md`，上传 TGZ 和 SHA256。

已有 GitHub CLI 登录时，可在构建源码目录执行：

```bash
gh release create v1.1.3 \
  build_release/packages/t170-factory-1.1.3-Linux-aarch64.tar.gz \
  build_release/packages/t170-factory-1.1.3-Linux-aarch64.tar.gz.sha256 \
  --repo SuperJack0228/T170-WheeledRobot-Factory-Auto \
  --title "T170 Factory v1.1.3" \
  --notes-file packaging/RELEASE_NOTES_1.1.3.md
```

若仍在联调，先保存为 GitHub 草稿，不将未验收范围描述为生产稳定。旧版说明和交付物保留，不覆盖。

## 4. 传给 124 等已部署机器人

接收机器人先结束任务、停止主程序和网页，确认调度 SDK 及运行环境配套。以下命令在 120 执行：

```bash
T170_RUNTIME="$HOME/t170-build-v1.1.3/build_release/runtime/t170-factory-1.1.3-Linux-aarch64"
ssh ti5robot@192.168.113.124 \
  'mkdir -p "$HOME/t170/releases/t170-factory-1.1.3-Linux-aarch64"'
rsync -a --partial --progress "$T170_RUNTIME/" \
  ti5robot@192.168.113.124:t170/releases/t170-factory-1.1.3-Linux-aarch64/
```

用户名按现场实际修改。首次传输是完整运行目录；需要跨版本减少传输时，可加 `--copy-dest=/接收机上旧运行包的绝对路径`。不使用 `--link-dest` 共享可编辑配置，也不向旧运行目录覆盖写入。

在 124 的新目录执行，最后一项填 **124 自己当前实际使用**、包含 `config/deployment.yaml` 的旧目录：

```bash
cd "$HOME/t170/releases/t170-factory-1.1.3-Linux-aarch64"
./deploy/receive_update.sh --robot-id 124 \
  --from-workspace /home/ti5robot/本机旧运行包或持久工作区
```

接收流程校验传输完整性、系统架构、最低 SDK 与动态依赖，然后核对机器人身份、备份并导入本机配置。保留相机 SN、机型、快捷参数、手眼、任务标定和令牌；共享默认值按旧模板进行三方合并，本地修改保留。失败恢复目标目录，旧目录不变；不会自动运行设备。

```bash
./deploy/run_maintenance.sh
```

另开终端在新目录执行 `./deploy/run_web.sh`。确认实际编号和机型后测试，再进入调度。其他机器人同理，只替换编号、IP 和本机旧配置路径，禁止用 120 的配置替代。

## 5. 首次部署与回退

全新机器人从 GitHub 下载并校验 TGZ／SHA256，解压后按本机编号建立档案，例如：

```bash
./deploy/setup_robot.sh TH-T170C-0125 --model 3 \
  --head-serial 本机头相机SN --left-serial 本机左手相机SN --right-serial 本机右手相机SN
./deploy/run_maintenance.sh
```

5 kg 使用 `--model 5`。默认手相机左图不旋转、右图旋转 180°；No.124 的特殊配置仅在导入它自己的旧档案时保留。参考像素、示教补偿按本机向导生成，不复制其他机器人记录。

回退时停止新版，启动保留的旧目录。若 SDK 同时升级，先确认旧应用与当前 SDK 兼容。此次接收不会自动修改 systemd 的启动根目录；验证后再调整开机自启动入口。
