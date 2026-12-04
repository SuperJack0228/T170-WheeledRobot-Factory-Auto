# V1.2.1 构建与部署

源码冻结标签为 `v1.2.1`，版本由 `packaging/VERSION` 管理。保留原 `v1.2.0` 标签，后续新机使用同一份 V1.2.1 原生运行包。发布说明为 `packaging/RELEASE_NOTES_1.2.1.md`。

## 120 构建一次

将冻结提交及标签推送到 GitHub 后，在 120 已配置的环境执行。使用独立、干净的构建源码目录，不从正在运行的目录打包本机配置：

```bash
conda activate human_interaction_env
git clone --branch v1.2.1 --single-branch \
  git@github.com:SuperJack0228/T170-WheeledRobot-Factory-Auto.git \
  "$HOME/t170-build-v1.2.1"
cd "$HOME/t170-build-v1.2.1"
./packaging/build_release.sh
```

脚本会编译主程序和独立动腰工具，检查 SDK、动态依赖及实际压缩包，不启动设备。生成：

```text
build_release/packages/t170-factory-1.2.1.tar.gz
build_release/packages/t170-factory-1.2.1.tar.gz.sha256
build_release/runtime/t170-factory-1.2.1/
```

调度 SDK 接口版本为 1.13.0，允许 `~jammy1` 等发行／构建后缀。操作系统与架构仍记录并检查。`runtime/` 下的通用目录用于分发，不在里面建档或启动服务。

## 全新机器人

将 TGZ 和 SHA256 拷贝到新机器人，例如 `$HOME/t170/releases`，先在该目录执行：

```bash
sha256sum -c t170-factory-1.2.1.tar.gz.sha256
tar -xzf t170-factory-1.2.1.tar.gz
cd t170-factory-1.2.1
conda activate human_interaction_env
./deploy/bootstrap_robot.sh
```

脚本安装公司源、公钥及 SDK，扫描相机，然后输入编号、3/5 kg 型号和左右手 SN 分配。相同视觉环境下无需另外配置 Python。只查看相机 SN 用 `./deploy/bootstrap_robot.sh --scan-only`。

新机腰部仍在出厂低位时，停止主程序和生产服务，执行：

```bash
./deploy/first_waist.sh
```

`--dry-run` 可先只读编码器并查看规划，不使能或发运动。默认先升 Z≈0.35 m，再回 X=0，保持实际起始姿态；不会因接近日常软件限位或额外驱动余量而拒绝起步。真实驱动的限位保护仍有效。首台执行保留文本及 CSV 日志。

随后启动维护程序：

```bash
./deploy/run_maintenance.sh
```

另开终端，进入同一包目录和视觉环境，执行 `./deploy/run_web.sh`。通过本机向导建立抓放参考，再测试作业和调度。详细说明见 [新机首次部署](FIRST_ROBOT_SETUP.md)。

参数就在包内 `config/robots/本机编号/quick_params.yaml`，标定在 `config/calibration/本机编号/`。新机传送带 XY 使用本版参考值、Z 为 0；不能用 120 的整套配置或任务标定替代本机档案。

## 已部署机器人升级

停止接收机器人的主程序与网页，解压同一份 TGZ。进入新版目录，导入 **该机器人自己** 的旧配置。例如在 124：

```bash
./deploy/receive_update.sh --robot-id 124 \
  --from-workspace /home/ti5robot/124当前运行目录
./deploy/run_maintenance.sh
```

已有机器人不重新建档，不自动执行首次动腰，不把偏置重置成新机默认值。旧目录保留回退。程序二进制相同，编号、型号和标定分别保留。

也可直接 rsync 120 的未建档通用目录，在 120 执行：

```bash
ssh ti5robot@192.168.113.124 'mkdir -p "$HOME/t170/releases/t170-factory-1.2.1"'
rsync -a --partial --progress \
  "$HOME/t170-build-v1.2.1/build_release/runtime/t170-factory-1.2.1/" \
  ti5robot@192.168.113.124:t170/releases/t170-factory-1.2.1/
```

接收机仍须进入新目录执行 `receive_update.sh`。其他机器人替换 IP、编号和本机旧目录即可，不重新编译。本版没有新增批量 SSH 总控或自动切换 `current` 的功能。

## GitHub Release

在 120 确认实际构建的运行包后，在 GitHub Releases 选择 `v1.2.1`，正文使用发布说明并上传 TGZ、SHA256。已登录 GitHub CLI 时，在构建源码根目录执行：

```bash
gh release create v1.2.1 \
  build_release/packages/t170-factory-1.2.1.tar.gz \
  build_release/packages/t170-factory-1.2.1.tar.gz.sha256 \
  --repo SuperJack0228/T170-WheeledRobot-Factory-Auto \
  --title "T170 Factory v1.2.1" \
  --notes-file packaging/RELEASE_NOTES_1.2.1.md
```
