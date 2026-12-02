# V1.1.1：120 构建发布，124 从 rc.1 升级

日期：2026-12-01。版本源码固定为 v1.1.1，算法基线为 e4e98d0；本批仅补充交付、校验和配置迁移能力。120 的现场算法测试反馈与 124 的升级验证分别记录。

本地 Release 离线编译及 60／60 项 CTest 通过，包含真实本地 rsync 和实际 rc.1 配置回放；四份旧参考仍被加载器启用。验证记录位于源码 docs/validation/v1_1_1_20261201/，不代表已经在 124 执行动作。

交付分两条路径：GitHub Release 保存 TGZ 和 SHA256，局域网 rsync 传输同一构建的未建档通用运行目录。124 不需要拉源码或编译。构建脚本不启动设备、不自动上传 GitHub。

## 1. Mac 推送冻结源码

本地冻结提交和 v1.1.1 标签准备完成后，推送到原仓库：

```bash
cd /Users/superjack/Ti5/T170-field-review-20261111
git push origin deployment1117
git push origin v1.1.1
```

后续修改进入新提交，不移动 v1.1.1 标签，也不覆盖已经交付的同名压缩包。

## 2. 在 120 构建

使用独立目录，保留 120 原来的源码、参数和标定。构建期间停止机器人作业。

```bash
conda activate human_interaction_env
git clone --branch v1.1.1 --single-branch \
  git@github.com:SuperJack0228/T170-WheeledRobot-Factory-Auto.git \
  "$HOME/t170-build-v1.1.1"
cd "$HOME/t170-build-v1.1.1"
./packaging/build_release.sh
```

若该构建目录已经存在，不重复 clone；确认它是本次干净标签源码后使用。SDK 和视觉环境使用 120 当前已验证的版本。

ARM64 Linux 的输出为：

```text
build_release/
├── packages/
│   ├── t170-factory-1.1.1-Linux-aarch64.tar.gz
│   └── t170-factory-1.1.1-Linux-aarch64.tar.gz.sha256
└── runtime/
    └── t170-factory-1.1.1-Linux-aarch64/
        ├── bin/
        ├── lib/
        ├── config/                  未选择机器人的参考模板
        ├── share/config-template/   不可变配置模板，供升级比较
        ├── runtime_files.json       文件 SHA256、大小与执行权限
        ├── release.json             版本、源码提交、系统与架构
        └── deploy/
```

以实际架构和文件名为准。脚本检查安装目录依赖，生成清单，并重新解压 TGZ 核对清单和动态符号；全部通过才保留 rsync 运行目录。

通用包排除 No.120 档案、单机任务标定、网页令牌及多机访问令牌。保留的 No.124 参考档案用于新机建档；首次解压 selector 为 null，不会直接以任何机器人的身份启动。

**不要在 build_release/runtime 下建档、调参或启动机器人。** 它是分发源，改成本机运行目录后会被清单校验拒绝分发。

## 3. 发布 GitHub Release

在 GitHub 仓库的 Releases 创建 v1.1.1，标题填写 T170 Factory v1.1.1，正文使用 packaging/RELEASE_NOTES_1.1.1.md。上传 packages/ 中的 TGZ 和 SHA256 两个文件。

若构建机已有登录过的 GitHub CLI，也可在构建源码目录执行：

```bash
gh release create v1.1.1 \
  build_release/packages/t170-factory-1.1.1-Linux-aarch64.tar.gz \
  build_release/packages/t170-factory-1.1.1-Linux-aarch64.tar.gz.sha256 \
  --repo SuperJack0228/T170-WheeledRobot-Factory-Auto \
  --title "T170 Factory v1.1.1" \
  --notes-file packaging/RELEASE_NOTES_1.1.1.md
```

发布到 GitHub 与在局域网传给 124 相互独立。首次 124 升级尚待实机验证，发布说明保留这一边界。

## 4. 从 120 用 rsync 传给 124

以下假设两台上位机用户均为 ti5robot，124 地址为 192.168.113.124。用户名不同时修改目标用户名。命令在 120 执行：

```bash
T170_RUNTIME="$HOME/t170-build-v1.1.1/build_release/runtime/t170-factory-1.1.1-Linux-aarch64"
ssh ti5robot@192.168.113.124 \
  'mkdir -p "$HOME/t170/releases/t170-factory-1.1.1-Linux-aarch64"'
rsync -a --partial --progress "$T170_RUNTIME/" \
  ti5robot@192.168.113.124:t170/releases/t170-factory-1.1.1-Linux-aarch64/
```

源路径结尾的 / 表示复制该目录里面的内容。首次进入空目录会传完整运行文件；以后再次执行相同传输可以续传并跳过相同文件。跨新版本目录需要指定旧目录作比较基准，不能仅凭命令叫 rsync 就认为一定是差分传输。

这里不使用 --delete，也不直接写入 124 的旧包。不能把 120 已运行并建档的目录作为源；接收入口会核对未建档状态、文件清单、系统和架构。

## 5. 在 124 导入它自己的旧配置

先结束任务，正常停止 124 的主程序和网页。如果是 systemd 启动，先停止对应服务。软件更新不会自动恢复调度或启动动作。

124 的调度 SDK 必须支持本版的文字异常接口。若仍是旧版，在确认公司软件源提供对应 1.12 接口版本后更新：

```bash
sudo apt update
sudo apt install --only-upgrade ti5-jindi-faactory-robot-client
conda activate human_interaction_env
```

已有正确版本不重复升级。接收入口用 ldd -r 检查缺失库及未解析符号；依赖不兼容时在导入配置前停止。SDK 更新不是 TGZ 自动完成的内容。

进入新目录，在 124 执行：

```bash
cd "$HOME/t170/releases/t170-factory-1.1.1-Linux-aarch64"
./deploy/receive_update.sh \
  --robot-id 124 \
  --from-workspace "$HOME/.config/t170-factory/workspace"
```

最后一行是首批 rc 默认使用的旧持久工作区，必须以 124 实际生效位置为准。如果实际配置已改到旧运行包内，就填那个旧包根目录。填写包含 config/deployment.yaml 的目录，不填写 config/ 本身，也不填写旧程序产生的临时 runtime。

接收入口执行以下流程：

1. 验证传输文件、未建档状态、系统架构及动态依赖。
2. 检查旧配置实际选中的编号确实为 TH-T170C-0124，身份和引用没有指向其他机器人。
3. 备份旧配置，复制到新目录；旧目录保持原样。
4. 保留 124 的本机参数和标定；按发布基线升级未被本地修改过的共用默认值，补齐新字段。
5. 用新版实际配置加载器校验；失败则恢复新目录原配置。成功后打印实际编号、配置路径、备份及迁移记录，不启动硬件。

模型指纹不匹配、导致旧任务参考被加载器忽略时，也会拒绝升级并回滚，避免“文件还在、实际没有启用”的静默降级。本次实际 rc.1 配置的左右抓取和左右放置参考均通过加载检查。

## 6. 这次哪些保留，哪些升级

| 内容 | 处理 |
|---|---|
| 编号、3/5 kg 选择、相机 SN、设备配对和工具参数 | 保留 124 的原值 |
| 抓放高度、XYZ 偏置、已有逐行调参、速度等 quick_params 值 | 保留；不执行过去的自动清零／下移 5 mm |
| 头手相机标定、抓放任务参考 | 保留原文件和指纹；不复制 120 的参考，也不伪造新指纹 |
| 124 相机安装方向 | 保留左 180°／右 0° 的特殊配置 |
| 旧四个导航站点 | 转入机床组配置，尽量匹配原组；自定义组合保留为新组 |
| 软件共用默认值、模型引用 | 旧值未修改时升级到新默认，例如 best1103 → best1130；本地修改保留并记录 |
| 其他机器人档案、标定 | 不导入本机生效配置；新目录只保留本次选中机器人 |
| 本机令牌 | 原来存在时保留；没有的由新网页服务首次生成 |

共享配置采用旧发布默认值、本地现值、新默认值三方比较。不能识别旧基线时保留现值并补新文件，不猜测覆盖。不可变模板用于下一次升级识别哪些值是现场修改。

rc.1 的旧字段会做必要的结构迁移，例如已删除的旧手相机三维修正字段退出生效配置；原始内容仍在备份中。保留参数不等于旧参数必然适合所有新行为，首次 124 动作效果仍需现场确认。

## 7. 验证、日志与回退

在 124 新目录启动维护：

```bash
./deploy/run_maintenance.sh
```

另开终端，在相同目录：

```bash
./deploy/run_web.sh
```

先确认启动摘要为 124、3 kg 和本机配置路径，再验证原有抓放。通过后再使用 ./deploy/run_production.sh 进入自动调度。

实际配置位于当前运行目录 config/，快捷参数为 config/robots/TH-T170C-0124/quick_params.yaml；备份位于 ~/.local/state/t170/config_backups/时间戳/。新版本的 field 日志按运行包规则保存在状态目录。

需要回退时停止新版主程序与网页，从保留的旧包／旧入口启动；本次未修改旧工作区。SDK 若也升级过，回退程序前还需确认旧程序与当前 SDK 接口兼容，必要时配套恢复 SDK 版本。本版不自动修改 systemd 的 T170_INSTALL_ROOT。

## 后续更新

当前入口用于先验证一次 120 → 124 的“传程序、保本机配置”。后续新版本沿用相同的未建档运行目录和校验方式。

需要在新目录减少重复传输时，可以在 rsync 中指定 --copy-dest=/124上旧运行包的绝对路径。该路径属于接收端，且必须在 124 存在。与 --link-dest 不同，--copy-dest 不让可编辑配置和旧目录共享硬链接。切换前仍执行新目录的 receive_update.sh，导入 124 当时实际使用的最新配置。
