# G2《Harder, Better, Faster, Stronger》30 秒高潮舞蹈 + 音乐 V3

适用环境：

- 智元精灵 G2 轮式人形机器人
- GDK SDK 4.1.5
- Ubuntu + ROS 2 Humble
- `/usr/bin/python3.10`
- PyCharm

程序状态：**AUTOMATED TESTED / DRY_RUN_READY**  
自动化结果：**20/20 通过；真实时钟 100 Hz 调度测试通过**  
默认安全状态：`ENABLE_REAL_MOTION = False`

> V3 已完成代码、离线轨迹和安全门验证，但尚未完成真机运动验收。当前只能执行菜单 1（离线 dry-run）和菜单 2（真机只读 preflight）。

## 1. 文件

- `g2_harder_better_faster_stronger_dance_v3.py`：V3 主程序。
- `g2_reference_snapshot_20261211.json`：2026-12-11 GDK 4.1.5 只读 Probe 的 22 关节参考快照。
- `reports/runtime_logs/g2_dance_v3_dry_run_reference.json`：本次生成并验证的离线报告。
- `tests/test_g2_dance_v3.py`：20 项离线和 Mock GDK 自动化测试。
- `TEST_REPORT_G2_HBFS_DANCE_V3.md`：完整测试结果和真机剩余验收项。
- `README_G2_HBFS_DANCE_V3.md`：运行和安全说明。

## 2. V3 相比 V2 的关键改动

1. 使用真实读取的 22 个运动关节名称、`motor_position` 和关节限位做离线回归基准。
2. 真机每次启动重新读取状态和限位，不使用历史姿态直接控制。
3. V2 的整段 `Env.execute_trajectory()` 改为 GDK 文档要求的普通模式 `Robot.joint_servo_control()`，100 Hz 发送，明确禁用低延时模式。
4. 每个轨迹点进行 0.05 rad 限位裕量、最大速度、最大加速度和调度延迟检查；越限直接拒绝，不静默裁剪。
5. 音乐、22 关节舞蹈和底盘转向使用同一 `time.monotonic()` 时间基准。
6. 异常时停止后续关节指令并连续发送底盘零速；未知姿态或异常中断后不自动回位。只有正常完成才用 3 秒平滑回到启动姿态。
7. 增加分组 `micro-test`、底盘方向测试和精确口令门禁。
8. 自动把每次 dry-run、preflight、micro-test、chassis-test 和 show 报告写入 `reports/runtime_logs/`。
9. 内置已验证的 GDK 环境启动逻辑：加载 `env.sh`、系统 Expat 和 `~/gdk_compat_test` adapter 兼容路径，方便 PyCharm 直接运行。

## 3. 30 秒编排

| 时间 | 编排 |
|---|---|
| 0-10 s | 面向观众；0.4-4.2 s 双臂欢迎/伸展意图；继续正面节拍舞蹈 |
| 10-15 s | 底盘平滑左转到理论约 20°，双臂和上半身继续同步舞蹈 |
| 15-20 s | 从左侧平滑转到理论右侧约 20°，保持相同节拍的镜像舞蹈 |
| 20-27 s | 回正面，进入幅度最大的高潮段 |
| 27-30 s | 双臂打开抬起，头部轻微向下，保持结束造型 |
| 正常结束后 | 3 秒平滑返回程序启动姿态，不计入 30 秒表演 |

底盘角度由开环角速度积分得到，理论净角度约为 0；实际方向和角度受地面、轮胎和底盘控制器影响，必须真机标定。

## 4. 已完成离线验证

本次参考姿态 dry-run 结果：

- 22 个运动关节全部存在。
- 30 秒、100 Hz，共 3001 个轨迹点。
- 0.20 幅度下，所有点通过真实参考限位检查。
- 最大估算关节速度：约 0.124941 rad/s，小于程序上限。
- 最大估算关节加速度：2.500000 rad/s²，不超过程序分组上限。
- 预留两侧各 0.05 rad 后，最小剩余限位距离约 0.039283 rad。
- 底盘理论净积分角约 -0.0003°，数值上接近 0。
- 已测试幅度范围：0.05、0.20、0.60。
- 已通过 Python 3.10 语法树检查、Python 编译检查、阶段边界、22 维轨迹、限位、速度、加速度、底盘净积分和默认运动总闸检查。

这些检查不证明无自碰撞，也不证明动作方向和视觉效果正确。

## 5. 当前只执行这两步

### 5.1 PyCharm 离线 dry-run

1. 使用 `/usr/bin/python3.10` 打开主程序。
2. 不填写参数，直接点击 **Run**。
3. 菜单输入：

```text
1
```

正常输出应包含：

```text
DRY RUN PASS：22 关节、3001 点、限位/速度/加速度检查通过。
```

此模式不导入 GDK，不连接机器人，不播放音乐，不发送运动指令。

### 5.2 真机只读 preflight

再次运行程序，菜单输入：

```text
2
```

程序会自动使用当前已经验证过的：

- `~/.cache/agibot/app/env.sh`
- `/lib/x86_64-linux-gnu/libexpat.so.1`
- `~/gdk_compat_test/libgdk_adapter.so.SOVERSION`
- `/usr/bin/python3.10`

正常输出应包含：

```text
PRECHECK PASS：未发送任何关节、底盘或音频指令。
GDK release: GDKRes.kSuccess
```

生成的文件类似：

```text
reports/runtime_logs/g2_dance_v3_preflight_YYYYMMDD_HHMMSS.json
```

在审查该报告前，不要修改 `ENABLE_REAL_MOTION`，不要选择菜单 3-8。

## 6. 后续真机分阶段顺序

只有 preflight 报告通过并完成现场安全准备后，才可把源码顶部：

```python
ENABLE_REAL_MOTION = False
```

改为：

```python
ENABLE_REAL_MOTION = True
```

然后严格按以下顺序，每次只执行一个动作并检查报告：

1. 菜单 3：双臂 micro-test，精确口令 `EXECUTE_V3_MICRO_TEST`。
2. 菜单 4：腰部 micro-test，同一精确口令。
3. 菜单 5：头部 micro-test，同一精确口令。
4. 菜单 6：底盘左转测试，精确口令 `EXECUTE_V3_CHASSIS_TEST`。
5. 菜单 7：底盘右转测试，同一精确口令。
6. 全部方向、无碰撞、无限位报警且底盘回零正确后，才可菜单 8 完整表演，精确口令 `EXECUTE_G2_DANCE_V3`。

首次完整真机仍使用默认 `amplitude=0.20`，不要直接提高到 0.60。

## 7. 音乐文件

程序不附带、下载或分发歌曲音频。请使用有合法使用权的音源，自行确认高潮起点，并准备正好 30 秒的 48 kHz、双声道 PCM WAV。

可用命令：

```bash
python3 g2_harder_better_faster_stronger_dance_v3.py prepare-audio \
  --source "/合法音源/Harder_Better_Faster_Stronger.mp3" \
  --start <高潮起始秒数> \
  --duration 30 \
  --output ./hbfs_chorus_30s.wav
```

再使用官方 `data_push`/运维工具配置机器人媒体路径。默认机器人端路径：

```text
/home/agi/gdk_resources/media_pack/hbfs_chorus_30s.wav
```

SDK 4.1.5 文档没有提供精确 seek/停止播放接口，因此不要把整首歌曲传给 `play_audio()`。

## 8. 现场安全条件

- 室内、平整地面，机器人周围至少半径 1 米净空。
- 无观众测试，一名操作员专门负责急停。
- 开始前测试无线终端软急停和机器人背部物理急停。
- 不关闭机器人主动安全功能。
- 不接触腋下、肘关节内侧等夹伤区域；脚远离轮子。
- 不站在机器人与墙面之间。
- 任何方向异常、卡顿、通信超时、非零错误码、碰撞、异响、底盘不归零或姿态未知时，立即停止并按物理急停。
- 异常后不要在未知姿态下重跑程序。

## 9. 当前结论

V3 已开发完成并通过离线静态与轨迹验证；当前交付状态是 **DRY_RUN_READY**，不是 **REAL_MOTION_READY** 或 **VERIFIED**。下一次只应完成菜单 1 和菜单 2，并以新生成的 preflight 报告作为是否进入 micro-test 的依据。
