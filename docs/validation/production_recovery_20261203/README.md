# 2026-12-03 生产恢复回归记录

基于现场提交 `b47ebff` 的未提交开发修改；源码摘要见 `provenance.json`。未操作真实设备。

- `build.txt`、`configure.txt`：离线构建及生产源文件编译检查。
- `ctest.txt`：62 项测试全部通过。HTTP 测试使用本机临时端口。
- `reach_replay.txt`：两次现场放置目标；左手原位无解，双臂前伸 20 mm 后可达。包括竖直抬离预检查。
- `motion_after.txt`、`timing_comparison.csv`：相同输入的计划轨迹时间对比。运行配置为解析后的 No.124 档案，包含 No.120 现场关节姿态样例；使用参考 MDH 后端，不是电机实测。

本次未验证机器人 Linux SDK 链接、实际运动速度、碰撞间隙及现场调度交互。下次测试应同时保留终端日志、`dispatch_metrics`、配置快照和 `visual_servo` CSV。
