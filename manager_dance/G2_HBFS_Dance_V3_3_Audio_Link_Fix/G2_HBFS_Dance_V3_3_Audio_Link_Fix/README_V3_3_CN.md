# G2 HBFS Dance V3.3（GDK 4.1.5 音频链路重构版）

## 本版解决的问题

V3.2 把两个不同的路径概念混在了一起：

- 开发机本地 WAV：用于 Python `wave` 模块检查格式。
- 机器人交互板远端媒体：用于 `Interaction.play_audio()` 实际播放。

V3.3 将两者彻底分离：

- `DEFAULT_LOCAL_AUDIO_PATH`：`程序目录/media/hbfs_chorus_30s.wav`
- `DEFAULT_REMOTE_AUDIO_PATH`：`/home/agi/gdk_resources/hbfs_chorus_30s.wav`

程序还按 GDK 4.1.5 文档示例执行以下顺序：

1. `gdk_init()`
2. 创建 `Interaction()`
3. 等待 1 秒，让远端交互链路完成初始化
4. `set_audio_switch(True)`
5. `set_volume(...)`
6. `play_audio(机器人端绝对路径)`
7. 保持会话，不再通过 `set_audio_switch(False/True)` 模拟停止播放
8. 最后 `gdk_release()`

完整舞蹈中的音频调用已移回主线程，避免跨线程使用非线程安全的 Interaction 对象。

## 文件

- `g2_harder_better_faster_stronger_dance_v3_3.py`：完整新版程序
- `README_V3_3_CN.md`：本说明
- `VALIDATION_V3_3.json`：离线验证结果
- `SHA256SUMS.txt`：文件校验值

本包不包含音乐文件。请继续使用已有合法授权的 `media/hbfs_chorus_30s.wav`。

## 安装

把新版 `.py` 放到原 V3.2 程序所在目录，确保目录结构如下：

```text
G2_HBFS_Dance_V3_2_Larger_Motion/
├── g2_harder_better_faster_stronger_dance_v3_3.py
├── media/
│   └── hbfs_chorus_30s.wav
└── reports/
    └── runtime_logs/
```

程序默认保持：

```python
ENABLE_REAL_MOTION = False
ENABLED_MOTION_MODES = frozenset()
```

因此音频链路测试不会触发关节或底盘运动，完整舞蹈也不会被意外启动。

## 推荐测试顺序

### 1. 离线回归

```bash
/usr/bin/python3.10 g2_harder_better_faster_stronger_dance_v3_3.py self-test
```

预期：`QUICK SELF-TEST PASS: 26/26`

### 2. 离线 WAV 检查

```bash
/usr/bin/python3.10 g2_harder_better_faster_stronger_dance_v3_3.py audio-check
```

### 3. 确认机器人端文件

```bash
~/.cache/agibot/app/gdk/tools/media_manager ls \
/home/agi/gdk_resources/hbfs_chorus_30s.wav
```

V3.3 的 `audio-test` 也会自动执行同样的只读确认。

### 4. 单独测试 10 秒音乐链路

```bash
/usr/bin/python3.10 g2_harder_better_faster_stronger_dance_v3_3.py audio-test \
  --local-audio "$(pwd)/media/hbfs_chorus_30s.wav" \
  --remote-audio /home/agi/gdk_resources/hbfs_chorus_30s.wav \
  --volume 35 \
  --seconds 10
```

输入确认口令：

```text
PLAY_AUDIO_ONLY_V3_3
```

也可以直接运行程序并选择菜单 `A`。

日志中的 `play_audio_returned_without_exception=true` 只代表 SDK 调用未抛异常；最终是否真正播放音乐，仍以现场听到的声音为准。

### 5. 只读真机预检

```bash
/usr/bin/python3.10 g2_harder_better_faster_stronger_dance_v3_3.py preflight
```

## 完整舞蹈前的安全要求

不要因为音频恢复就直接运行完整舞蹈。保持真机运动总闸关闭，直到以下项目全部重新通过：

1. `dry-run`
2. `preflight`
3. 双臂 `micro-test`
4. 腰部 `micro-test`
5. 头部 `micro-test`
6. 底盘左、右方向测试
7. 无观众、至少 1 米净空、物理急停可用且有人专门负责急停

只有现场复核源代码并明确授权后，才可逐项修改 `ENABLE_REAL_MOTION` 和 `ENABLED_MOTION_MODES`。不要一次启用全部模式。

## 与 V3.2 的关键差异

- 不再把开发机本地路径传给 `play_audio()`。
- 不再把远端路径交给本地 `wave.open()`。
- 播放前自动调用 `media_manager ls` 确认远端资源。
- `Interaction()` 创建后等待 1 秒。
- 音频配置和播放保持在同一主线程。
- 不再通过关闭再开启全局音频开关“停止”音乐。
- 音频报告不再把“调用返回”误写成“实际播放成功”。
- 手动修改过的 V3.2 中 `ENABLE_REAL_MOTION=True` 和 `show` 白名单已恢复为安全默认关闭。
