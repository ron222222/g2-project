# VERIFIED_TESTS.md
# G2 产品视觉抓取 - O10 灵巧手迁移真机验证记录

项目 ID：

g2_product_vision_grasp_o10

项目根目录：

C:\Users\lzhang295\OneDrive - kochind.com\OpEx\创新中心\具身智能\G2_Project\inverse_kinematicas-basice-grasping

---

## 1. 本文件用途

本文件只记录：

已经拥有实际证据支持的开发验证结果。

目的：

- 防止新聊天重复已经完成的测试
- 防止把程序生成误认为真机验证
- 防止不同版本结果混淆
- 防止另一个 G2 项目的验证结论串入本项目
- 快速找到当前未验证边界

---

## 2. 证据等级

统一使用：

### STATIC_CHECKED

代码已经完成语法 / 静态检查。

不代表运行通过。

### DRY_RUN_PASS

程序 Dry Run 完成。

不代表机器人产生真实运动。

### READ_ONLY_HARDWARE_PASS

真实机器人状态读取通过。

没有运动命令。

### COMMAND_ACCEPTED

API 接受了命令。

不等于机器人实际产生期望运动。

### PHYSICAL_MOTION_OBSERVED

用户或可靠状态数据观察到真实物理运动。

### PARTIALLY_VERIFIED

流程的一部分经过真实验证。

完整目标尚未完成。

### FULL_SEQUENCE_VERIFIED

完整目标流程经过真机验证。

### HARD_BLOCKED

安全逻辑主动阻断执行。

### FAILED

测试没有满足目标。

### CODE_EXISTS_NOT_VALIDATED

代码已经存在，但没有足够运行 / 真机证据。

### SUPERSEDED

已经被新版本和更强证据替代。

---

# TEST-001
## GDK 4.1.5 产品抓取基线 Dry Run

程序：

90 系列 GDK 4.1.5 产品视觉抓取基线

相关报告：

g2_pick_gdk415_v3_report.json

测试类型：

GDK 4.1.5 启动 / Dry Run

证据等级：

DRY_RUN_PASS

结果：

PASS（仅限 Dry Run 范围）

已经确认：

- GDK 4.1.5 启动流程可以执行
- 可以读取机器人 / 末端相关信息
- 实际末端信息能够被发现
- 运行过程中发现 O10 相关硬件
- Dry Run 可以避免真实运动

没有确认：

- G2 完整真实运动
- O10 产品抓取
- 完整视觉抓取循环
- Lift
- Transfer
- Release

重新测试条件：

- GDK 版本变化
- 硬件变化
- Python / ROS 环境变化
- 后续证据发生冲突

---

# TEST-002
## 右 O10 状态与 Joint 读取

程序：

91 系列右 O10 表征程序

硬件：

右侧 OmniHand O10

测试类型：

Read Only Hardware Probe / Joint Characterization

证据等级：

READ_ONLY_HARDWARE_PASS

已经确认：

- 可以访问右 O10 相关状态
- 可以读取 Joint State
- 已获得可用于开发的 Joint Order / Joint Contract 实机证据
- 可以检查 Enable / Error / State

没有确认：

- 所有关节全范围运动
- 每一个 Command 与物理角度完全一致
- 产品抓取姿态
- 完整 Open / Close

重新测试条件：

- O10 硬件变化
- GDK 版本变化
- Joint Contract 改变
- 最新运行结果发生冲突

---

# TEST-003
## 右 O10 受控真机物理运动

程序：

91 系列右 O10 Motion Characterization

硬件：

右 O10

测试类型：

受控真实运动

证据等级：

PHYSICAL_MOTION_OBSERVED

结果：

PARTIAL PASS

已经确认：

- 受控 O10 指令能够产生真实可见物理运动
- 项目已经超过“只发送命令”的验证阶段
- O10 可以进入继续做抓取姿态表征的阶段

没有确认：

- 每个 Joint 均完成完整表征
- 所有 Command 值和实际物理角度完全对应
- 完整 Open
- 完整 Close
- 产品抓取能力

因此：

不要重新从“O10 到底会不会动”开始。

---

# TEST-004
## Large Arc v7 OPEN Stage 01 / 02

程序：

91_g2_right_o10_terminal_large_arc_v7_fixed.py

报告：

91_g2_right_o10_terminal_large_arc_v7_fixed_report_20261201_221806.txt

硬件：

右 O10

测试目标：

扩大手掌 Open / Close 范围

证据等级：

PARTIALLY_VERIFIED

结果：

OPEN_STAGE_01：PASS

OPEN_STAGE_02：PASS

完整序列：未完成

已经确认：

- OPEN_STAGE_01 已执行
- OPEN_STAGE_02 已执行
- 大角度 Opening 方向已经产生有效的受控行为

没有确认：

- 后续 Opening Stage
- 完整 Open
- 所有 Closing Stage
- 完整 Close / Fist
- 完整 14 Stage
- 全序列重复性

---

# TEST-005
## Large Arc v7 Safety Hard Block

程序：

91_g2_right_o10_terminal_large_arc_v7_fixed.py

报告：

91_g2_right_o10_terminal_large_arc_v7_fixed_report_20261201_221806.txt

硬件：

右 O10

涉及 Joint：

Thumb ABAD

证据等级：

HARD_BLOCKED

观察结果：

非目标偏差约：

0.018154 rad

程序 Hard Stop 阈值：

0.015 rad

最终进度：

02 / 14

已经确认：

- Safety Gate 检测到非目标 Joint 偏差
- 偏差超过 Hard Stop
- 程序没有自动继续发送后续 Stage
- 安全逻辑实际发挥作用

尚不能确认偏差原因。

可能需要区分：

- 真实机构耦合
- 控制耦合
- Joint Mapping
- 传感器 / State 回读
- 目标向量问题
- 实际非预期运动

重要：

不得为了完成 14 Stage 而直接放大 Hard Stop 阈值。

---

# TEST-006
## 后续 v7 Startup / Safety Session

程序：

91_g2_right_o10_terminal_large_arc_v7_fixed.py

报告：

91_g2_right_o10_terminal_large_arc_v7_fixed_report_20261202_102223.txt

硬件：

右 O10

最终进度：

00 / 14

证据等级：

READ_ONLY_HARDWARE_PASS

已经确认：

运行进入启动 / 状态 / 安全检查阶段。

本 Session 未确认：

- OPEN
- CLOSE
- Large Arc Motion
- 完整 Stage Sequence

因此：

这份报告不能被解释成：

“v7 Open / Close 已完成”。

---

# TEST-007
## Large Arc v8

程序：

91_g2_right_o10_terminal_large_arc_v8.py

当前已确认 Report：

未确认

证据等级：

CODE_EXISTS_NOT_VALIDATED

已经确认：

- v8 源码存在

没有确认：

- 实际运行成功
- 真机打开
- 真机关闭
- Opening 范围
- Closing 范围
- Safety Gate 行为
- 完整 Sequence
- 重复性

下一步证据至少应包含：

1. PyCharm Console 输出
2. 程序生成的 Report（如有）
3. 用户真机观察
4. 必要时 Joint Before / After 数据

---

# 3. 当前明确不能写成 FULL_SEQUENCE_VERIFIED 的功能

以下功能尚不能记为完整验证：

- 右 O10 完整大角度 Open
- 右 O10 完整握拳
- 右 O10 完整产品 Grasp Pose
- O10 产品抓取力是否足够
- G2 右臂 + O10 PreGrasp
- YOLO 引导的 O10 产品抓取
- 抓取后 Lift
- Transfer
- Release
- 完整自动产品视觉抓取循环

---

# 4. 不需要无理由重复的基础测试

除非条件变化，否则不要从头重复：

- GDK 4.1.5 是否能够启动
- 是否能够发现 O10
- 右 O10 状态是否能够读取
- Joint State 是否能够读取
- O10 是否能够产生真实物理运动
- Safety Gate 是否具有阻断能力

应该继续测试：

最新未验证边界。

---

# 5. 新测试记录规则

每次完成真机测试后必须记录：

测试日期：

程序文件：

程序版本：

对应 Report：

机器人：

硬件侧：

测试目标：

用户输入：

实际观察：

Joint Before：

Joint Target：

Joint After：

程序结果：

证据等级：

确认内容：

未确认内容：

是否允许进入下一阶段：

---

# 6. 验证升级规则

示例：

CODE_EXISTS_NOT_VALIDATED
↓
STATIC_CHECKED
↓
DRY_RUN_PASS
↓
READ_ONLY_HARDWARE_PASS
↓
COMMAND_ACCEPTED
↓
PHYSICAL_MOTION_OBSERVED
↓
PARTIALLY_VERIFIED
↓
FULL_SEQUENCE_VERIFIED

并不是每个程序都必须经过所有等级。

但不能跳过证据直接写：

FULL_SEQUENCE_VERIFIED。

---

# 7. 项目隔离规则

本文件只能记录：

inverse_kinematicas-basice-grasping

项目证据。

禁止把：

dual_arm_grasping_blue_basin

中的测试复制成本项目 VERIFIED 结果。

即使两个项目使用：

同一台 G2
同一个 O10
同一个 GDK 4.1.5

测试结论也不能自动继承。

原因：

硬件姿态、程序、任务目标、目标对象、初始状态和 Safety Gate 条件可能不同。

---

# 8. 旧测试如何处理

历史证据不要删除。

如果新版本已经完整覆盖旧版本：

将旧测试标记为：

SUPERSEDED

而不是：

删除。

这样后续可以追溯：

为什么开发从 A 变成 B。

---

# 9. CURRENT_STATUS 更新规则

只有出现以下情况时才需要更新 CURRENT_STATUS.md：

- Current Program 改变
- Current Blocker 改变
- 一个重要未验证项变为 VERIFIED
- Safety 结论改变
- 项目从 O10 表征阶段进入系统集成阶段
- 系统集成进入真实产品抓取阶段

不要因为：

改了一行日志

就修改 CURRENT_STATUS。

这样 CURRENT_STATUS 才能保持短、准、稳定。