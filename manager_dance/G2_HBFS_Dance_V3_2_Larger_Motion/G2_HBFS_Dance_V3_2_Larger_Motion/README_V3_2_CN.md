# G2 HBFS 舞蹈 V3.2（大幅动作 + 音频诊断版）

适用：智元精灵 G2、GDK SDK 4.1.5、Python 3.10。

## 先说结论

- V3.1 完整表演失败的直接触发点是 `PlayAudio failed`；报告随后记录 `audio: RuntimeError: PlayAudio failed`，音频线程设置停止事件，主线程因此报“启动前已停止”。舞蹈轨迹尚未开始发送。
- V3.1 使用硬编码路径 `/home/agi/gdk_resources/media_pack/hbfs_chorus_30s.wav`，而当前工作站用户目录是 `/home/isaac-workstation`。这个路径/文件不匹配是首要怀疑原因；GDK 日志中的 `result: 2` 本身不能在没有官方枚举说明时武断解释为某一种具体错误。
- V3.1 默认幅度系数只有 `0.20`，离线报告的峰值仅为：双臂 0.036107 rad（2.07°）、头部 0.015544 rad（0.89°）、腰部 0.013994 rad（0.80°），因此现场感觉动作很小是程序设计结果，不是机器人没有执行。
- V3.2 默认幅度改为 `0.55`，并放大编舞基准动作；离线峰值约为：双臂 0.165097 rad（9.46°）、头部 0.075105 rad（4.30°）、腰部 0.056395 rad（3.23°）。分别约为 V3.1 的 4.57、4.83、4.03 倍。

## V3.2 主要改进

1. 默认幅度由 0.20 提升到 0.55，可在命令行用 `--amplitude 0.20` 到 `0.60` 调整。
2. 重新编排腰部、头部、双臂欢迎和结束造型，增加舞台可见性。
3. 保留 V3.1 的 22 关节实时限位、速度/加速度限制、反馈跟踪、异常保持和两级授权。
4. 分组 Micro-test 目标也放大约 2–3 倍，并把单程时间延长到 2 秒，先慢速验证方向和空间。
5. 默认音乐路径改为程序包内：`media/hbfs_chorus_30s.wav`，不再依赖错误的 `/home/agi` 路径。
6. 新增 `audio-check`：离线验证文件存在、约 30 秒、48 kHz、双声道、16-bit PCM。
7. 新增 `audio-test`：仅播放 3 秒音乐，不发送关节或底盘指令。
8. 在完整舞蹈申请底盘控制和发送运动前先校验音乐文件；音乐缺失或格式错误时直接退出。
9. 底盘控制权失败时给出明确的 PNC 忙碌提示。

## 音乐文件需要下载吗？

**需要。** 程序包不包含《Harder, Better, Faster, Stronger》音频。请自行取得合法授权的本地音源；不要从不明来源下载。程序只负责从你提供的音源截取并转换。

将音源放到任意本地路径后执行：

```bash
/usr/bin/python3.10 g2_harder_better_faster_stronger_dance_v3_2.py \
  prepare-audio \
  --source "/你的合法音源路径/Harder_Better_Faster_Stronger.mp3" \
  --start 你选择的高潮起点秒数
```

默认输出为：

```text
当前程序目录/media/hbfs_chorus_30s.wav
```

需要系统已安装 `ffmpeg`。程序会自动转换为 48 kHz、双声道、16-bit PCM WAV，并再次校验。

## 推荐测试顺序（不要跳级）

### 1. 快速离线回归

```bash
/usr/bin/python3.10 g2_harder_better_faster_stronger_dance_v3_2.py self-test
```

或交互菜单输入 `0`。预期 `24/24 PASS`。

### 2. 生成大幅动作 Dry Run

```bash
/usr/bin/python3.10 g2_harder_better_faster_stronger_dance_v3_2.py dry-run
```

或菜单 `1`。默认动作幅度为 0.55。

### 3. 检查音乐文件

菜单输入 `9`，只做离线 WAV 检查，不连接 GDK、不运动。

### 4. 独立播放音乐

菜单输入 `A`，输入口令：

```text
PLAY_AUDIO_ONLY_V3_2
```

程序只播放约 3 秒，不发送运动指令。只有这一步通过，才继续完整表演。

### 5. 真机只读 Preflight

菜单输入 `2`。确认 22 个关节、错误码、实时限位及全身状态正常。

### 6. 重新做 V3.2 分组测试

V3.1 的小幅动作验收不能代替 V3.2。每次只授权一个模式：

```python
ENABLE_REAL_MOTION = True
ENABLED_MOTION_MODES = frozenset({"arms"})
```

依次现场验证菜单 `3`（双臂）、`4`（腰部）、`5`（头部）。每次修改白名单时不要同时启用其他模式，完成后恢复关闭。

### 7. 底盘测试

先确保无线控制终端没有运行中、暂停或未退出的导航/PNC 任务，再分别授权 `chassis-left`、`chassis-right`，执行菜单 `6`、`7`。

### 8. 完整表演

只有音频、三组关节和左右底盘都通过后，才单独授权：

```python
ENABLE_REAL_MOTION = True
ENABLED_MOTION_MODES = frozenset({"show"})
```

执行菜单 `8`。现场必须保持至少 1 米净空、物理急停可用，并安排专人负责急停。

## 已完成的离线验证

- Python 3.10 语法编译：PASS。
- 单元测试：15/15 PASS。
- 内置快速测试：24/24 PASS。
- 30 秒 Dry Run：PASS（22 关节、3001 点）。
- 默认幅度：0.55。
- 最小剩余安全裕量（已扣除 0.05 rad 预留）：0.038700 rad，位于 `idx13_head_joint3`。
- 最大速度：0.35 rad/s（达到软件上限但未超过）。
- 最大加速度：2.50 rad/s²（达到软件上限但未超过）。

以上都是离线结果，不等于 V3.2 真机大幅动作验收。