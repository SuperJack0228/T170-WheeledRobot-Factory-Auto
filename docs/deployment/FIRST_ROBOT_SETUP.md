# 新机器人首次部署

本工具从 V1.2.1 起随运行包交付。原始 V1.2.0 归档不包含这些入口和动腰二进制；原 `v1.2.0` 标签保持不动。120 构建和其他机器人接收步骤见 [V1.2.1 部署](V1_2_1_RELEASE.md)。

进入源码或新版运行包目录，激活现有视觉环境。部署脚本不会启动主程序、调度或腰部运动。

```bash
conda activate human_interaction_env
./deploy/bootstrap_robot.sh
```

脚本依次完成：

1. 安装 `deploy/apt/` 中从 120 整理出的公司源和 **APT 公钥**，不复制 SSH 密钥、私钥或整套系统配置。同名源/公钥有变化时先留备份。
2. 执行 APT 更新，按 `deploy/apt/sdk_packages.txt` 安装项目使用的 SDK 和其依赖；调度 SDK 从源里选择满足当前 1.13.0 声明的完整包版本，接受 `~jammy1` 等后缀，不安装不匹配的新版；不执行整机 `apt upgrade`。
3. 扫描已连接的 RealSense 相机，打印型号、SN、USB 类型和物理端口；不打开视频流。
4. 终端输入机器人编号及 3 kg／5 kg 型号。唯一的 D435 自动认作头相机；手相机通过序号或 SN 指定左手，剩余一台作为右手，避免按 USB 枚举顺序猜左右。
5. 调用现有建档工具，写入本机编号、型号、相机 SN 和网页地址。左手图不旋转，右手图旋转 180°。已有档案不会被重新覆盖。

软件安装阶段可能需要输入 sudo 密码。应使用普通机器人用户运行本入口，避免用 `sudo ./deploy/bootstrap_robot.sh` 创建 root 所有的配置。

环境已齐全时用 `./deploy/bootstrap_robot.sh --skip-sdk`；只查询 SN 用 `./deploy/bootstrap_robot.sh --scan-only`。已知 SN 时也可直接传入：

```bash
./deploy/bootstrap_robot.sh --skip-sdk --robot-id 125 --model 3 \
  --head-serial 本机头SN --left-serial 本机左手SN --right-serial 本机右手SN
```

## 出厂低位首次动腰

先停止主程序和生产自启动服务。在源码模式先构建一次；新运行包已包含该工具，不用编译：

```bash
cmake -S . -B build_robot -DCMAKE_BUILD_TYPE=Release
cmake --build build_robot --target t170_waist_bootstrap --parallel 3
```

执行以下命令会真正控制腰部，手臂、相机及调度均不启动：

```bash
./deploy/first_waist.sh
```

工具读取五轴编码器和驱动限位，保持起始躯干姿态，先锁住当前 X/Y 缓慢升到腰部模型坐标 Z≈0.35 m，确认到位后保持高度把 X 回到 0。已经高于 0.35 m 时不会先降腰。默认笛卡尔速度 0.015 m/s、关节速度不超过 0.08 rad/s；必要时延长时间，不追赶延迟后集中下发指令。

这是独立的首次恢复路径，不经过日常工作区和脚踝 ±120° 软件限位，也不给驱动限位加内缩余量。允许从贴近驱动限位处起步；实际回读略超界时，规划只允许原有越界量不增加，终点必须回到范围内。不改驱动限位，不允许继续向界外运动，也不自动重试失败路径。

`./deploy/first_waist.sh --dry-run` 只连接并读取腰部、计算路径，不使能、不发送运动。Ctrl+C 中止推进并尝试保持实际位置，不执行 Home、不主动关闭承重电机。跟随明显落后、驱动报错或编码器异常时中止；保留日志便于核对。

源码日志在 `field_logs/YYYYMMDD/first_waist_*.log/.csv`，运行包日志在 `~/.local/state/t170/logs/YYYYMMDD/`。首次恢复未完成前，不进入生产调度。完成后正常启动：

```bash
./deploy/run_maintenance.sh
```

另开终端执行 `./deploy/run_web.sh`，继续本机抓放标定。

## 新机默认偏置

新建档案时从 `config/defaults/new_robot_quick_params.yaml` 写入本机 `quick_params.yaml`，只有传送带抓放偏置使用此一次性模板。XY 固定为本次 120 参数，Z 均为 0，单位 mm：

| 动作 | 左手 XYZ | 右手 XYZ |
| --- | --- | --- |
| 传送带一抓取 | 50, 110, 0 | -20, 110, 0 |
| 传送带二抓取 | 40, 110, 0 | -30, 110, 0 |
| 两条传送带放置 | -70, -15, 0 | 0, -15, 0 |

模板不是运行时参数层。建档后仅修改本机 `config/robots/本机编号/quick_params.yaml`；已有 120、124 及接收升级的档案保持原值，不批量清零现场调好的 Z。
