# G2 HBFS 舞蹈 V3.1（安全加固版）

适用环境：智元精灵 G2、GDK SDK 4.1.5、Python 3.10。

## 本版修正

1. **GDK 环境路径**：在 `source ~/.cache/agibot/app/env.sh` 前清空 shell 位置参数，避免 `env.sh` 把 Python 文件路径误当成 SDK 根目录。
2. **Micro-test 隔离**：双臂测试仅向 14 个手臂关节发指令；腰部仅 5 个；头部仅 3 个。
3. **返回值兼容**：兼容 `GDKRes.kSuccess`、整数 `0` 和布尔返回；未知返回类型按失败处理。
4. **在线反馈**：运动中每 0.1 秒读取受控关节的真实位置和错误码；连续跟踪误差超限时中止。
5. **异常保持**：异常后读取当前位置并短时发送保持目标；若无法确认，报告明确要求物理急停。
6. **独立授权**：真机动作需要总闸和单模式白名单同时通过。授权 `arms` 不会同时授权腰、头、底盘或完整舞蹈。
7. **快速回归**：新增 `self-test`，不导入 GDK、不连接机器人，开发修改后可在约 1 秒内完成核心回归。

## 文件

- `g2_harder_better_faster_stronger_dance_v3_1.py`：V3.1 主程序。
- `test_g2_dance_v3_1.py`：离线单元测试。
- `reports/g2_dance_v3_1_quick_self_test.json`：内置快速测试报告。
- `reports/g2_dance_v3_1_dry_run.json`：30 秒、22 关节、3001 点离线轨迹报告。
- `reports/unittest_v3_1.txt`：单元测试输出。

## 加快开发测试的推荐顺序

每次修改代码后先运行：

```bash
/usr/bin/python3.10 g2_harder_better_faster_stronger_dance_v3_1.py self-test
```

或在交互菜单输入 `0`。只有在轨迹、限位、速度或加速度逻辑发生变化时，再运行：

```bash
/usr/bin/python3.10 g2_harder_better_faster_stronger_dance_v3_1.py dry-run
```

完整离线单元测试：

```bash
/usr/bin/python3.10 -m unittest -v test_g2_dance_v3_1.py
```

## G2 上的首次验证

先保持默认值：

```python
ENABLE_REAL_MOTION = False
ENABLED_MOTION_MODES = frozenset()
```

1. 运行 V3.1，输入 `0`，确认快速测试通过。
2. 输入 `2`，执行一次 V3.1 真机只读 preflight；确认不再出现把 `.py/lib` 当目录的警告。
3. 审查新 preflight 报告中的 22 个关节、错误码、当前位置、限位和全身状态。
4. 在以上检查、现场净空和急停验证完成前，不要启用任何真机模式。

## 仅授权双臂 Micro-test

只有现场条件和 V3.1 preflight 均确认通过后，才可临时改为：

```python
ENABLE_REAL_MOTION = True
ENABLED_MOTION_MODES = frozenset({"arms"})
```

然后运行菜单 `3`。程序还会要求输入精确口令 `EXECUTE_V3_1_MICRO_TEST`。测试完成后立即恢复默认关闭状态。

不要在尚未分别验收腰部、头部、左右底盘方向及音频同步时，把 `show` 加入白名单。

## 已完成的离线验证

- Python 语法编译：通过。
- 单元测试：11/11 通过。
- 内置快速测试：19/19 通过。
- 默认 dry-run：通过（22 关节、3001 点、30 秒）。
- 与 V3 参考报告的 8 组核心轨迹指标逐项一致。
- 默认真机运动总闸：已验证会阻止双臂命令。

这些结果不等于真机运动验收；V3.1 仍需要在 G2 上执行新的只读 preflight 和分组低幅动作测试。
