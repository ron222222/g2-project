# Current Status - G2 + OmniHand O10

- **更新时间：** 2026-12-01
- **当前项目：** `dual_arm_grasping_blue_basin`
- **文档位置：** `docs/status/CURRENT_STATUS_G2_O10.md`
- **当前阶段：** 左 OmniHand O10 关节响应表征 + Tray PreGrasp Characterization
- **安全状态：** 120 Tray PreGrasp 仍被 `HARD_BLOCKED` 阻止；原因明确前不得绕过 Gate 或放大动作

---

# 1. 最终目标

使用 G2 左右机械臂 + 左右 OmniHand O10 协同抓取塑料料盆。

最终流程：

Vision
→ Tray XYZ
→ Dual Arm PrePosition
→ Hand OPEN
→ PREGRASP
→ CONTACT
→ GRASP
→ Low Lift
→ Load Validation
→ Transport
→ Release

---

# 2. 开发环境与项目路径

- Ubuntu
- ROS 2 Humble
- Python：`/usr/bin/python3.10`
- GDK：`agibot_gdk 4.1.5`
- IDE：PyCharm

项目根目录：

```text
dual_arm_grasping_blue_basin
```

Windows：

```text
C:\Users\lzhang295\OneDrive - kochind.com\OpEx\创新中心\具身智能\G2_Project\dual_arm_grasping_blue_basin
```

Ubuntu 目标路径（必须在工作站上核对实际 Git 同步目录后再作为最终值）：

```text
/home/isaac-workstation/g2-project/dual_arm_grasping_blue_basin
```

旧路径 `.../G2_Project/dual_arm` 与 `/home/isaac-workstation/g2-project/dual_arm` 不再作为本项目的权威根路径。

统一目录约定：

- GDK 资料：`PROJECT_ROOT/docs/reference/GDK_SDK_4.1.5.md`
- Robot Model / URDF：`PROJECT_ROOT/assets/robot_model/`
- 报告：`PROJECT_ROOT/artifacts/reports/<program_id>/`
- GDK 日志：`PROJECT_ROOT/artifacts/logs/gdk/`
- 状态文档：`PROJECT_ROOT/docs/status/`

迁移 101～121 的旧程序时仅修正路径发现和输出位置，不改变已经验证的 Robot/GDK/运动逻辑。

---

# 3. GDK 权威资料

本项目唯一权威 GDK 文档位置：

```text
PROJECT_ROOT/docs/reference/GDK_SDK_4.1.5.md
```

涉及 O10 的 API、Joint Mapping、End State、Motion Control、Enum 和 Parameter 时，必须先查询该文档，不得根据旧代码或记忆猜测接口。

---

# 4. 已确认O10重要事实

robot.get_joint_states()

不负责返回 O10 全部末端关节状态。

O10 状态读取已经确认与：

robot.get_end_state()

有关。

因此：

get_joint_states()

和：

get_end_state()

不能混用。

---

# 5. O10 TF

历史 Probe 已成功读取：

左 O10 五个指尖 TF。

右 O10 五个指尖 TF。

说明：

Finger Tip TF Chain已经存在并可用于后续几何分析。

---

# 6. Tool0

left_tool0_body

和：

arm_l_end_link

之间的真实关系应使用当前机器人 TF 确认。

不能继续套用以前 OmniPicker 的：

0.14308 m

TCP offset。

右侧同样处理。

---

# 7. 当前 Tray 几何

上口：

约 440 × 320 mm

底部：

约 377 × 263 mm

高度：

约 100 mm

盆沿内宽：

约 12 mm

盆沿厚：

约 1 mm

下翻边：

约 8 mm

圆角：

约 R50 mm

---

# 8. Tray抓取思路

目标不是单纯依赖大夹紧力。

设计：

Thumb进入Tray内部。

Four Fingers移动到Tray外侧。

四指利用Tray向下翻边形成托扣。

抓取阶段：

OPEN
→ PREGRASP
→ CONTACT
→ GRASP

---

# 9. 112

程序：

112_g2_left_o10_move_ee_pos_zero_delta_hold_v1.py

状态：

VERIFIED

结果：

零增量 HOLD 已实机通过。

意义：

确认了：

Baseline Capture
Target Vector
Confirmation Gate
Command Chain

后续程序逐步改为：

PyCharm Console直接输入确认口令

而不依赖长Terminal命令。

---

# 10. 113 / 114

状态：

局部 VERIFIED

测试：

左 O10 食指 PIP

约：

-0.020 rad

和：

+0.020 rad

已经完成受控单关节测试。

注意：

这个结论不能外推为：

全部 O10 Joint

都已经确认方向和响应。

---

# 11. 115

程序：

115_g2_left_o10_single_joint_response_characterization_v1.py

目的：

建立：

Command Increment
→ Joint State Change
→ Visible Motion

之间的关系。

这一步开始从单纯“API能不能发送”进入：

Joint Response Characterization。

---

# 12. 116

程序系列：

116_g2_left_o10_multi_joint_characterization_v1.py

116_g2_left_o10_multi_joint_characterization_v2.py

116_g2_left_o10_multi_joint_characterization_v3.py

状态：

PARTIALLY VERIFIED

重要结果：

历史116 v2报告指出：

idx42

左 O10 无名指 PIP

执行约：

-0.010 rad

命令时：

API曾接受命令

但没有观察到预期运动。

这个现象仍然需要谨慎调查。

可能原因不能直接猜，需要检查：

- Deadband
- Joint Mapping
- Command Direction
- State Refresh
- Command Hold
- Target Delta
- Mechanical Response

---

# 13. 117

程序系列：

117_g2_left_o10_hand_pose_characterization_v1.py

117_g2_left_o10_hand_pose_characterization_v2.py

目标：

从单个关节进入：

Multi Joint Hand Pose

用户实际反馈：

早期测试中不容易肉眼看到手指动作。

说明之前的动作增量可能：

太小

或者：

落在可见响应阈值以下。

---

# 14. 118

程序：

118_g2_left_o10_visible_motion_characterization_v1.py

118_g2_left_o10_visible_motion_characterization_v2.py

关键结果：

118 v2之后，用户确认：

能够看到手指动作。

状态：

VERIFIED - Visible Motion

这是一个重要里程碑。

说明：

Command
→ State
→ Physical Visible Motion

已经至少在部分测试关节和动作范围内建立联系。

但是：

Visible Motion

不等于：

Safe Grasp Motion

两者仍然需要区分。

---

# 15. 119

程序：

119_g2_left_o10_thumb_finger_pregrasp_characterization_v1.py

目标：

Thumb
+
Four Fingers

组合形成初步 PREGRASP。

当前进入：

Thumb + Finger Geometry

阶段。

继续开发前必须读取：

119实际源码

和实际运行结果

不能只根据程序名称判断成功程度。

---

# 16. 120

程序：

120_g2_left_o10_tray_pregrasp_pose_characterization_v1.py

以及：

120_g2_left_o10_tray_pregrasp_pose_characterization_v2.py

目标：

建立 Tray PreGrasp Hand Pose。

重要问题：

执行120 v2时出现：

command latch: HARD_BLOCKED

当前状态：

BLOCKED

在 HARD_BLOCKED 原因明确之前：

不要继续放大动作。

不要删除 Gate。

不要绕过 Gate。

---

# 17. HARD_BLOCKED 当前处理原则

需要确认 HARD_BLOCKED 到底来自：

程序自己的 Safety Latch

还是：

Current State Difference

或者：

Joint Limit

或者：

Joint Mapping

或者：

Start Pose

或者：

Previous Motion State

或者：

Collision

或者：

GDK Error

或者：

Robot Mode

正确处理方法：

读取120_v2源码

→ 找出所有 HARD_BLOCKED 触发路径

→ 对照完整 Console Output

→ 找到实际失败 Gate

→ 生成 Read Only Diagnosis

而不是：

直接解除 HARD_BLOCKED

---

# 18. 121

当前开发：

121_g2_left_o10_thumb_abad_response_threshold_characterization_v1.py

目标：

Thumb ABAD Response Threshold Characterization

主要目的是确认：

Thumb ABAD

的：

Direction
Deadband
Response Threshold
Visible Motion Threshold
Safe Increment

当前不能假设121已经实机验证完成。

继续开发前应读取：

121实际源码

+
121最新运行输出。

---

# 19. 当前必须区分的四个状态

以后 O10 运动结果不能只写：

Success

必须区分：

COMMAND_ACCEPTED

GDK接受命令。

STATE_CHANGED

实时State发生变化。

VISIBLE_MOTION_CONFIRMED

用户实际看到对应Finger运动。

TARGET_REACHED

实时状态达到目标范围。

这是后续O10 Characterization的标准结果格式。

---

# 20. O10运动安全原则

每次测试至少检查：

Joint Name

Joint Index

Joint Order

Current Position

Target Position

Delta

Lower Limit

Upper Limit

Remaining Margin

Error Code

Collision

Robot Mode

Motion State

Baseline State

---

# 21. Baseline规则

执行运动前捕获：

Immutable Baseline

后续所有目标都基于同一个明确 Baseline 计算。

避免：

当前状态不断变化

导致目标计算逐步漂移。

---

# 22. 单次动作规则

每次真机测试：

只发送一次。

不自动：

Repeat

Reverse

Reset

Retry

Increase Delta

确认动作后：

重新读取 End State。

然后比较：

Before
Target
After
Delta
Error

---

# 23. Thumb ABAD测试原则

Thumb ABAD 是 Tray PreGrasp 的关键 Joint。

不能直接跳到大动作。

需要采用：

HOLD
→ Very Small Delta
→ Small Delta
→ Visible Delta

逐步确认。

每一步：

只执行一次。

然后检查：

State Change
Visible Motion
Direction
Limit Margin

一旦方向错误：

停止。

一旦 STATE没有变化：

停止自动继续增加。

---

# 24. Tray PreGrasp几何目标

OPEN：

所有手指远离 Tray Rim。

PREGRASP：

Thumb进入 Tray内部区域。

Four Fingers位于 Tray外侧。

没有真实夹紧。

CONTACT：

手指缓慢接近 Rim / 下翻边。

GRASP：

Four Fingers开始利用约 8 mm 下翻边形成托扣。

同时 Thumb进行小量内部支撑。

目标不是：

强力夹紧Tray侧壁。

---

# 25. 第一版视觉策略

采用：

Fixed Pick Zone

人员或上游设备将 Tray 放到固定区域。

视觉执行：

YOLO
+
Depth
+
TF
+
Stable Gate

输出：

Tray X
Tray Y
Tray Z
Confidence
Stable

暂时：

不做底盘视觉Servo。

不要求完整6D Pose。

双臂负责：

Small Position Compensation。

---

# 26. Stable Gate初始设计

历史建议初始量级：

XYZ deviation：

约 < 5 mm

Confidence：

约 > 0.8

这些只是初始工程值。

后续必须根据真实 Tray 数据进行调整。

---

# 27. 载荷验证路线

第一阶段不直接测试约1 kg满载。

按照：

Empty Tray
约0.05 kg

↓

Lift 20–30 mm

↓

Lift 50 mm

↓

0.25 kg

↓

0.5 kg

↓

1.0 kg

↓

Short Transport

逐级增加。

---

# 28. 当前项目状态

GDK 4.1.5基础环境：

ESTABLISHED

O10 Finger Tip TF：

HISTORICALLY VERIFIED

O10 End State：

INTERFACE IDENTIFIED

112 Zero Delta HOLD：

VERIFIED

113/114 Finger PIP：

PARTIALLY VERIFIED

115 Single Joint Characterization：

STARTED

116 Multi Joint Characterization：

PARTIALLY VERIFIED

118 Visible Motion：

VERIFIED

119 Thumb/Finger PreGrasp：

STARTED

120 Tray PreGrasp：

BLOCKED BY HARD_BLOCKED

121 Thumb ABAD Threshold：

CURRENT DEVELOPMENT

Right O10：

NOT SYSTEMATICALLY CHARACTERIZED

Dual Hand Coordination：

NOT YET VERIFIED

Empty Tray Lift：

NOT YET VERIFIED

Payload Carry：

NOT YET VERIFIED

---

# 29. 当前推荐下一步

不要马上进入122复杂运动。

首先读取：

120_g2_left_o10_tray_pregrasp_pose_characterization_v2.py

以及：

121_g2_left_o10_thumb_abad_response_threshold_characterization_v1.py

和最近运行报告。

---

# 30. 第一优先开发任务

建立：

HARD_BLOCKED Read Only Diagnosis

要求一次读取：

- O10 Current State
- 10 Joint Values
- Baseline Difference
- Limit
- Limit Margin
- Error Code
- Collision
- Motion State
- Current Mode
- Latch State
- Planned Target

然后逐项显示：

PASS

FAIL

BLOCKING

程序：

不得发送 O10运动。

不得发送机械臂运动。

---

# 31. 第二优先开发任务

如果 Read Only Diagnosis全部正常：

继续121 Thumb ABAD Characterization。

按照小步递增。

每一步：

人工确认
→ 一次动作
→ Read Back
→ Visible Check

---

# 32. 第三优先开发任务

Thumb ABAD确认后：

重新建立 Tray PreGrasp。

只有以下条件都确认后才能进入：

Thumb Direction Verified

Finger PIP Direction Verified

Finger Mapping Verified

Finger Tip TF Available

HARD_BLOCKED Cause Resolved

Joint Limit Safe

PreGrasp Geometry Safe

---

# 33. 后续路线

Left O10 verified

↓

Right O10 Characterization

↓

Left PreGrasp

↓

Right PreGrasp

↓

Dual Arm Dry Run

↓

Dual Arm Approach

↓

Stop Before Contact

↓

Contact Characterization

↓

Empty Tray Low Lift

↓

Payload Test

↓

Transport

---

# 34. 下一次聊天推荐输入

继续G2 + O10项目。

请从项目根目录读取：

PROJECT_CONTEXT.md

docs/status/CURRENT_STATUS_G2_O10.md

120_g2_left_o10_tray_pregrasp_pose_characterization_v2.py

121_g2_left_o10_thumb_abad_response_threshold_characterization_v1.py

以及最新运行报告。

先分析 HARD_BLOCKED 的实际触发条件。

如果需要开发诊断程序，只允许 Read Only，不发送 O10、机械臂、腰部或底盘运动命令。
## 双臂料盆视觉定位接口

详细视觉状态维护在 `docs/status/CURRENT_STATUS_VISION.md`。

当前双臂料盆项目已经拆分独立视觉开发线。

视觉线开发编号：

201 Tray YOLO Detection
202 Tray Depth XYZ
203 Camera -> base_link XYZ
204 Stable Gate

视觉线职责截止于输出稳定的 TrayPose，
不负责底盘、双臂或 O10 控制。

统一接口：

TrayPose:
    x: float          # m, base_link
    y: float          # m, base_link
    z: float          # m, base_link
    confidence: float
    stable: bool

当前第一阶段假设：

- 绿色塑料料盆
- 上口约 440 x 320 mm
- 底部约 377 x 263 mm
- 高约 100 mm
- 圆角约 R50
- 人工/上游设备将料盆放置于固定 Pick Zone
- 料盆长边基本摆正
- 第一版 YOLO 只检测一个 class：tray
- 暂不要求 6D Pose
- 暂不要求 Segmentation
- 暂不进行底盘视觉 Servo
- 暂不进行复杂 Yaw 估计

视觉实现原则：
优先继承已经验证的右单臂程序中的
YOLO + Depth + Camera->base_link TF + Stable Product Gate，
不重新设计视觉框架。

双臂/O10 主线后续以稳定的 TrayPose 作为视觉输入，
抓取策略、双臂运动及 O10 手型仍由 `dual_arm_grasping_blue_basin` 项目中的双臂/O10 主线负责。
