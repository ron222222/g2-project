# G2《Harder, Better, Faster, Stronger》30 秒高潮舞蹈 + 音乐 V2

适用：智元精灵 G2，GDK SDK 4.1.5（Python）。

## 1. 实现内容

- 使用 `Interaction.play_audio()` 从 G2 扬声器播放机器人端 WAV。
- 使用 `Env.execute_trajectory()` 同步控制 22 个文档列出的运动关节：
  - 腰部 5 关节；
  - 头部 3 关节；
  - 左臂 7 关节；
  - 右臂 7 关节。
- 使用 `Pnc.request_chassis_control(0)` 和 `Pnc.move_chassis()` 控制底盘左右转动。
- 以单调时钟统一音乐、上半身轨迹和底盘三条时间线。
- 程序结束后底盘归零，并用 2 秒返回启动时记录的上半身姿态。

## 2. 30 秒编排

| 时间 | 编排 |
|---|---|
| 0-10 秒 | 正面舞蹈；前 4 秒包含双臂伸出/欢迎动作，随后进入节拍摆动 |
| 10-15 秒 | 一边舞动一边左转约 20°，面向左侧继续跳舞 |
| 15-20 秒 | 一边舞动一边从左侧转向右侧（总转角约 40°） |
| 20-27 秒 | 回到正面，进入幅度最大的高潮段 |
| 27-30 秒 | 双臂打开抬起，形成结束姿态并保持至音乐结束 |
| 音乐结束后 | 2 秒低速返回程序启动时记录的姿态（不计入 30 秒表演） |

默认 BPM 为 123；每拍生成一个轨迹点。底盘采用开环角速度积分，实际转角会受地面、轮胎和底盘控制器影响，必须真机校准。

## 3. 音乐文件说明

程序不附带、下载或分发歌曲音频。请使用你拥有合法使用权的音源，并自行确认高潮起点。

在开发机上安装 `ffmpeg` 后，可截取 30 秒高潮并转为 48 kHz、双声道 PCM WAV：

```bash
python3 g2_harder_better_faster_stronger_dance_v2.py prepare-audio \
  --source "/合法音源/Harder_Better_Faster_Stronger.mp3" \
  --start <高潮起始秒数> \
  --duration 30 \
  --output ./hbfs_chorus_30s.wav
```

SDK 文档说明，音频文件需通过官方工具配置路径；请使用 `data_push`/运维提供的工具将 WAV 放入机器人媒体目录。示例机器人端路径：

```text
/home/agi/gdk_resources/media_pack/hbfs_chorus_30s.wav
```

不要假定开发机上的 Windows 路径可以被机器人直接读取。

## 4. 离线检查（不会连接机器人）

```bash
python3 g2_harder_better_faster_stronger_dance_v2.py dry-run \
  --amplitude 0.20 \
  --output ./hbfs_dry_run.json
```

离线报告会列出：

- 30 秒分段；
- 轨迹点数量；
- 22 个关节的最大偏移量；
- 底盘角速度时间段；
- 发送给 `Env.execute_trajectory()` 的数组形状。

## 5. GDK 环境

开发机和 G2 直连并完成 GDK 4.1.5 安装后：

```bash
source ~/.cache/agibot/app/env.sh
```

先确认机器人可通信，音频已经存在于机器人端绝对路径。

## 6. 真机执行顺序

### 6.1 第一次：低幅度、无观众测试

1. 平整地面，清空机器人周围区域。
2. 检查物理急停与无线终端软急停。
3. 安排一人专门负责急停。
4. 先逐关节确认正负方向、限位和双臂无自碰撞。
5. 使用 `--amplitude 0.20`。

```bash
python3 g2_harder_better_faster_stronger_dance_v2.py run \
  --audio /home/agi/gdk_resources/media_pack/hbfs_chorus_30s.wav \
  --volume 35 \
  --amplitude 0.20 \
  --motion-delay 0.15 \
  --countdown 5 \
  --i-understand-safety \
  --i-verified-joint-directions
```

### 6.2 彩排：逐步增加幅度

低幅度测试无碰撞、无限位报警、底盘转角正确后，将幅度逐级提高，例如：

```text
0.20 -> 0.30 -> 0.45 -> 0.60
```

不要直接使用 1.0。若某个关节方向不符合动作意图，请修改程序 `_offsets_at()` 中对应关节的符号，而不是盲目增大幅度。

### 6.3 音画同步校准

若动作比音乐早：增大 `--motion-delay`。

若动作比音乐晚：减小 `--motion-delay`，但建议不小于 0。

推荐每次调整 0.03-0.05 秒：

```bash
--motion-delay 0.10
--motion-delay 0.15
--motion-delay 0.20
```

## 7. 关键安全设计与限制

- 程序启动时读取 `motor_position`，所有动作都在当前姿态附近生成，而不是假设全零姿态。
- 启动前读取全身状态；机械臂、腰部、头部或底盘存在非零错误码时拒绝运行。
- 读取 `get_joint_limits()` 并为每个目标值保留 0.05 rad 限位裕量。
- `SIGINT/SIGTERM` 会让底盘停止；但已提交给控制器的整段上半身轨迹未必可由该 Python 接口立即取消。
- 出现危险时不要依赖 Ctrl+C，应立即使用无线终端软急停或机器人背部物理急停。
- 底盘转向为开环控制，约 20°/40° 只是理论积分值；必须按实际地面校准。
- 关节限位不等于无自碰撞。双臂伸展、腋下和肘部区域必须重点验证。
- 程序需要机器人端正好 30 秒的音频片段；SDK 4.1.5 文档未给出精确 seek/停止播放接口，因此不要把整首歌直接传给 `play_audio()`。

## 8. 文件

- `g2_harder_better_faster_stronger_dance_v2.py`：主程序。
- `README_G2_HBFS_DANCE_V2.md`：部署、音频准备、离线测试和真机彩排说明。
