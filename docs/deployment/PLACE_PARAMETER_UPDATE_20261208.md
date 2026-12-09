# 第3/6排放置姿态与传送带松爪更新

本次是 V1.2.1 之后的开发更新，不移动已有发布标签。需要先更新 C++ 程序一次；旧程序不会读取新增的两个配置项。

## 参数位置

本机 `config/robots/本机编号/quick_params.yaml`：

```yaml
tray2_place:
  near_rpy_deg:
    left: [0, 55, -40]
    right: [0, 55, 40]
conveyor:
  place_release_close_ratio: 0.35
conveyor2:
  place_release_close_ratio: 0.35
```

`near_rpy_deg` 单位为度，依次为 roll、pitch、yaw。仅用于机器人视角的第3排、第6排及 `tray2ready1`；其他普通排继续使用 `tray2_place.rpy_deg`，最远第1排仍使用 `row1_rpy_deg`，抓取姿态和放置标定向导使用的第5排不变。上面列出的初值沿用当前姿态，没有额外改变角度。

`place_release_close_ratio` 是松爪后的闭合比例：0 全开、1 全合。原代码固定为 0.2，改为 0.35 会减少张开幅度。传送带一、二可独立修改；没有改变料盘放置的 `release_q_rad`。

旧档案没有新字段也能启动：第3/6排沿用普通姿态，传送带使用 0.35 默认值。补齐字段后网页参数页显示对应调节项。直接编辑 YAML 后执行 `./deploy/apply_config.sh`；主程序空闲可热更新，忙碌时保存为下次启动生效。

## 当前五台机器的更新分工

| 机器人 | 当前部署方式 | 本次更新入口 |
| --- | --- | --- |
| 120 | 源码 | 拉取后执行 build_update.sh，更新本机程序并生成通用更新目录 |
| 124 | 源码 | update_dev.sh，再执行 apply_place_update.sh |
| 168、173、170 | 发布包 | 接收同一份通用更新目录，分别导入各自本机配置 |

120 和 124 都可以作为构建机；以下沿用 120 举例。不需要把源码部署改成包部署。120 的工作是一次编译同时服务本机和三台包部署机器人，124 保持自己的源码更新流程。

## 包部署机器人：构建一次，再分发

Mac 提交并推送本轮代码后，在 120 的源码目录执行：

如果 120 正在运行这同一个源码目录，先结束任务并停止主程序和网页，再更新源码。

```bash
conda activate human_interaction_env
git pull --ff-only
./deploy/build_update.sh
```

`build_update.sh` 使用已有 `build_robot` 做增量编译，安装成通用更新目录，并检查真实 SDK、动态依赖、文件清单和系统架构。它不要求新标签或新版本号，不生成 TGZ，不发布 GitHub Release，不启动设备。输出类似：

```text
build_robot/updates/t170-update-20261208-143000-abcd/
```

目录名由本次构建生成，以终端实际输出为准；`release.json` 记录 Git 提交、更新时间标识和源码是否存在未提交修改。保持该目录未建档。168、173、170 收到的都是同一份程序，本机配置通过现有接收流程导入。120 源码本机在构建后执行 `./deploy/apply_place_update.sh`，随后从源码目录启动维护；不要在通用更新目录里给 120 建档。

以 168 为例，先停止 168 的主程序和网页。以下在 120 执行，将路径改为本次输出和 168 的实际目录：

```bash
T170_UPDATE="$HOME/T170-dev/build_robot/updates/t170-update-20261208-143000-abcd"
ssh ti5robot@192.168.113.168 'mkdir -p "$HOME/t170/releases/place-update"'
rsync -a --partial --progress "$T170_UPDATE/" \
  ti5robot@192.168.113.168:t170/releases/place-update/
```

若 168 的旧运行包在 `/home/ti5robot/t170/releases/t170-factory-1.2.1`，可在 rsync 中增加 `--checksum --copy-dest=/home/ti5robot/t170/releases/t170-factory-1.2.1`，利用接收机已有文件减少传输。不要直接覆盖正在运行的目录；下次更新换一个新的目标目录。

在 168 执行：

```bash
conda activate human_interaction_env
cd "$HOME/t170/releases/place-update"
./deploy/receive_update.sh --robot-id 168 \
  --from-workspace /home/ti5robot/t170/releases/t170-factory-1.2.1
./deploy/run_maintenance.sh
```

另开终端执行 `./deploy/run_web.sh`。其他机器人只替换 IP、编号和本机旧目录。接收流程保留各机的偏置、相机 SN、手眼和标定；新增姿态字段缺失时优先采用该机自己的普通放置姿态，而不是复制 No.120 的角度。已有新字段的本机调整也保留。

这次首次同步后，再调姿态或松爪比例就不涉及编译，仅需修改本机 YAML 或网页保存并应用。

## 124：保持源码更新

停止 124 的主程序和网页后，在它的源码目录执行 `./deploy/update_dev.sh`，再执行：

```bash
./deploy/apply_place_update.sh
```

补参脚本先确认配置检查器已更新，再备份本机快捷参数，补齐第3/6排姿态并把两条传送带的比例设为 0.35。不覆盖已有独立姿态，不导入其他机器人的配置；校验失败恢复原文件。它不连接或驱动机器人，重启维护/生产服务后加载。该路径会在每台源码机器人编译；需要节省多机编译时间时使用上面的单机构建分发方案。
