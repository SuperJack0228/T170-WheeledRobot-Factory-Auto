# V1.2.0 发布准备检查

日期：2026-12-04。分支：`deployment1117`。检查基线：`a5f7d14`。本轮准备改动尚未提交，未创建 `v1.2.0` 标签、机器人原生运行包或 GitHub Release。

## 检查结果

| 项目 | 结果 |
| --- | --- |
| 新目录 Release 配置与离线编译 | 通过 |
| CTest 全量回归 | 63/63，通过，11.27 s |
| SDK 匹配与错误处理 | 8 个 Python 测试方法通过，含多种版本后缀、旧版声明、未安装与未解析符号 |
| CPack 实际资源 TGZ | 短包名、顶层目录与 SHA256 通过 |
| 安装与升级 | 包内配置、外部工作区、rc.1 迁移、本机参数与标定保留、配置隔离与回退测试通过 |
| 模型权重 | best1015.pt、best1130.pt 的大小和 SHA256 与清单一致 |
| Shell 与补丁 | bash -n、git diff --check 通过 |
| 机器人原生链接、最终二进制 TGZ | 待 120 执行构建脚本 |

本轮只修改版本、打包、SDK 版本检查、文档及测试；`src/`、`include/`、`config/` 未做本地修改。现场动作与配置保留。

SDK 检查改为匹配 `1.13.0` 三段版本号，忽略 Debian epoch、发行号及构建后缀；保留安装状态与动态库检查。没有声明新匹配策略的旧包继续使用其最低版本规则。

同步修复了现场提交未更新的三处离线测试：跳过任务新增夹爪接口导致测试链接失败；传送带二左手 yaw 调整为 -55° 后配置基准未同步；新增 endurance 维护命令后命令清单期望未同步。新增覆盖确认跳过任务会发松爪命令、清理持件状态并接收下一任务，同时不额外 Home 或导航。未改变生产分支的跳过逻辑。

## 现场记录范围

12 月 3 日及 4 日上传日志包含六个调度会话，任务结束记录共 55 条 success、6 条 failed、1 条 interrupted，另有未完整结束的会话。这些记录不能直接换算为物理作业成功率。

12 月 4 日最后一轮 `run_1796350864747015_7244.jsonl` 记录 11 个任务成功、0 次 fault 上报；该会话结束状态为 aborted、code=-4，持续约 10 分 15 秒。更早轮次保留无料、放置伺服和持件恢复异常记录，不合并描述为全程无故障。各会话摘要见 `field_summary.json`。

现场日志构建标识包含 `dirty`，因此不能仅凭日志证明正式标签交付包逐字一致。用户已确认目前现场调度流程基本稳定；最终包仍由 120 的原生构建和交付包运行确认。

## 复现与证据

```bash
cmake -S . -B /tmp/t170-v120-audit-20261204/build \
  -DCMAKE_BUILD_TYPE=Release -DT170_SERVO_TESTS_ONLY=ON \
  -DPython3_EXECUTABLE=/Users/superjack/Ti5/T170-field-review-20261103/build/offline/python-env/bin/python3
cmake --build /tmp/t170-v120-audit-20261204/build -j4
ctest --test-dir /tmp/t170-v120-audit-20261204/build --output-on-failure -j4
```

编译与回归在 Mac 离线环境执行，未连接设备。生产任务、应用、动作等编译检查包含本次新增 endurance 实现；调度适配器使用测试接口替身，不能据此确认 Linux SDK ABI 或实际网络报文。CPack 测试使用无硬件的入口替身验证真实资源打包、搬移与配置迁移，不作为正式机器人二进制交付物。

- `configure.txt`、`build.txt`、`ctest.txt`：最终配置、构建及全量测试输出。
- `runtime_checks.txt`：脚本、权重和本轮改动范围核对。
- `field_summary.json`：现场会话及任务结果摘要。
- `provenance.json`：基线、准备状态与本轮文件指纹，不对自身和证据文件递归计算指纹。

构建、发布和升级操作见 [V1.2.0 发布部署](../../deployment/V1_2_0_RELEASE.md)。
