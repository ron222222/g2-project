# G2 Project Context

更新时间：2026-12-01

本文件用于在新的 Microsoft Copilot 普通聊天中快速恢复 G2 项目的长期开发背景、固定环境、目录结构、开发规则和真机安全边界。

历史聊天记录用于补充背景，但后续程序开发应优先依据：
当前实际源码、最新运行结果、GDK 4.1.5 官方文档和实机 Probe。

---

# 1. 项目总体目标

本项目围绕智元 G2 轮式具身机器人开展开发，目前包含两条主要技术路线。

## 1.1 G2 + YOLO 视觉抓取

主要技术：

- G2 Head RGB-D Camera
- YOLO
- OpenCV
- Depth
- TF
- Robot Motion Control
- Gripper / End Effector Control

目标流程：

YOLO识别
→ 获取产品位置
→ Depth获取距离
→ Camera XYZ
→ TF转换Base XYZ
→ 稳定性判断
→ 机械臂安全预定位
→ XY / 姿态补偿
→ PreGrasp
→ Grasp
→ Lift
→ Transport
→ Release
→ Return

长期目标不是完成单次 Demo，而是形成可以在真实生产场景中重复运行的识别、抓取、搬运和放置闭环。

---

## 1.2 G2 + 双臂 + OmniHand O10

当前重点：

- 左右 OmniHand O10 状态读取
- O10 关节映射确认
- 单关节响应测试
- 多关节组合测试
- Hand Pose Characterization
- Tray PreGrasp
- Tray Grasp
- 双臂协同
- 空盆低高度抬升
- 载荷测试
- 最终搬运

最终目标：

G2 使用左右双臂 + 左右 OmniHand O10 协同抓取塑料料盆，并逐步扩展到搬运任务。

---

# 2. 项目目录

Windows / OneDrive 根目录：

C:\Users\lzhang295\OneDrive - kochind.com\OpEx\创新中心\具身智能\G2_Project

主要目录：

G2_Project/
│
├── GDK_SDK_4.1.5.md
├── PROJECT_CONTEXT.md
├── CURRENT_STATUS_VISION.md
├── CURRENT_STATUS_G2_O10.md
│
├── inverse_kinematicas-basice-grasping/
│   └── G2 + YOLO 视觉抓取程序
│
└── dual_arm/
    └── G2 双臂 + OmniHand O10 程序

Ubuntu 工作站项目根目录通常为：

/home/isaac-workstation/g2-project/

视觉项目：

/home/isaac-workstation/g2-project/inverse_kinematicas-basice-grasping/

双臂项目：

/home/isaac-workstation/g2-project/dual_arm/

如果 Ubuntu 实际路径发生变化，以当前 PyCharm Project 和 Git 工作树的真实路径为准。

---

# 3. 固定开发环境

操作系统：

Ubuntu

ROS：

ROS 2 Humble

Python：

/usr/bin/python3.10

GDK：

agibot_gdk 4.1.5

IDE：

PyCharm

视觉环境主要包括：

- Ultralytics YOLO
- OpenCV
- NumPy
- RGB
- Depth
- TF

---

# 4. Python 环境规则

后续所有 G2 项目程序默认：

/usr/bin/python3.10

不使用项目 .venv 作为默认解释器。

不要要求为了运行新程序反复修改 PyCharm Run Configuration。

程序应尽量做到：

1. 可以直接在 PyCharm 中打开。
2. 点击 Run 即可启动。
3. 需要确认时在 PyCharm Console 输入。
4. 避免依赖很长的 Terminal 命令。
5. 自动适配当前已经配置好的 ROS2 Humble 和 GDK 4.1.5 环境。

---

# 5. GDK 开发最高原则

禁止猜测 GDK API。

涉及以下内容时：

- API
- Class
- Function
- Enum
- Parameter
- Return Type
- Joint Mapping
- Motion Mode
- SafeMode
- TF
- Camera
- End Effector
- Robot State
- Collision
- Force / Torque

必须优先查询：

GDK_SDK_4.1.5.md

然后根据需要继续核对：

1. 当前 Python Binding
2. help()
3. dir()
4. 函数签名
5. 只读 Probe
6. 实际机器人返回结果

禁止仅根据接口名称或以前使用其他机器人 SDK 的经验推断 GDK 行为。

---

# 6. GDK 版本历史

2026-11-16 左右，机器人程序环境进行了较大升级。

旧开发环境主要基于：

GDK 2.6.3

当前正式开发环境：

GDK 4.1.5

因此旧程序即使以前运行成功，也不能直接认为在 GDK 4.1.5 中接口完全兼容。

后续迁移必须检查：

- import
- object creation
- enum
- function signature
- parameter
- return type
- control prerequisite
- state interface
- error handling

---

# 7. 事实来源优先级

后续开发按照以下顺序判断事实。

## Priority 1

当前项目目录中的真实源码。

## Priority 2

当前程序最新真实运行结果，包括：

- Console output
- TXT
- JSON
- Log
- Report

## Priority 3

GDK_SDK_4.1.5.md

## Priority 4

当前 Python Binding 和只读 Probe。

## Priority 5

已经确认的实机测试结果。

## Priority 6

历史聊天记录。

## Priority 7

通用机器人经验。

通用经验可以用于提出假设，但不能直接作为 GDK 接口事实。

---

# 8. 新程序开发基本流程

开发下一版本之前必须优先执行：

1. 读取 PROJECT_CONTEXT.md。
2. 读取对应 CURRENT_STATUS.md。
3. 读取用户指定的基线 Python 程序全文。
4. 读取最近运行结果。
5. 如果涉及 GDK API，读取 GDK_SDK_4.1.5.md 相关内容。
6. 明确哪些内容已经 VERIFIED。
7. 明确哪些内容仍然是 HYPOTHESIS。
8. 再生成下一版本程序。

不能仅根据聊天记录重新构造已经存在的程序。

---

# 9. 程序版本管理

程序保持连续编号。

例如：

118_xxx_v1.py
118_xxx_v2.py
119_xxx_v1.py
120_xxx_v1.py
120_xxx_v2.py

升级已有程序时：

使用 _v2、_v3 等版本。

不要覆盖已经验证成功的旧版本。

文件名应该可以直接反映：

- 编号
- Robot
- Side
- End Effector
- Test Purpose
- Version

---

# 10. 程序状态定义

开发文件建议使用以下状态：

DRAFT
程序已经生成，但没有完成完整检查。

STATIC_CHECKED
已经完成 Python 语法和基本静态检查。

DRY_RUN_READY
已经具备只读或 Dry Run 条件。

REAL_MOTION_READY
前置检查已经完成，可以进入受控实机动作测试。

VERIFIED
已经由真实机器人运行结果确认。

BLOCKED
存在明确阻断问题，不应该继续运动测试。

---

# 11. 真机运动安全开发原则

任何可能导致以下设备运动的程序：

- G2机械臂
- OmniHand O10
- Waist
- Head
- Base

都必须采用安全优先策略。

基本流程：

READ ONLY PROBE
→ DRY RUN
→ USER CONFIRMATION
→ ONE CONTROLLED ACTION
→ VERIFY STATE
→ DECIDE NEXT STEP

---

# 12. Read Only Probe

Read Only Probe 只能：

- 初始化 GDK
- 获取 Robot
- 获取 Joint State
- 获取 End State
- 获取 TF
- 获取 Camera
- 获取 Error Code
- 获取 Collision
- 获取 Motion State
- 获取 Mode
- 获取 Wrench

不能发送任何运动命令。

---

# 13. Dry Run

Dry Run 应完成：

- 捕获当前不可变 Baseline
- 计算目标向量
- 计算 Joint Delta
- 检查 Joint Limit
- 检查 Workspace
- 检查 TF
- 检查 Target Dimension
- 检查 Motion Gate
- 打印计划动作

但不实际下发运动命令。

---

# 14. 人工确认

真机运动前必须让用户在 PyCharm Console 输入精确测试口令。

不能使用：

y
yes
Enter

作为高风险运动的唯一确认方式。

应该使用类似：

EXECUTE_XXX_TEST

这样的明确确认口令。

---

# 15. 真机运动原则

确认后：

只发送一次受控命令。

禁止：

- 自动重复发送
- 自动增加动作幅度
- 自动反向
- 自动 Reset
- 自动解除安全 Gate
- 自动跳过 Collision
- 自动跳过 Limit

---

# 16. 执行后验证

不能只看：

API command success

必须同时检查：

COMMAND_ACCEPTED

STATE_CHANGED

VISIBLE_MOTION_CONFIRMED

TARGET_REACHED

必要时保存执行前后的完整状态。

---

# 17. 异常停止条件

出现以下情况之一时停止继续运动：

- HARD_BLOCKED
- GDK Error
- Communication Timeout
- Joint Limit
- Collision
- TF Invalid
- Current State Unknown
- Motion Direction Unexpected
- API Accepted but State Does Not Change
- Robot Pose Unknown After Exception

异常后不得在未知姿态下直接重新运行程序。

---

# 18. Wrench / Force Torque 规则

机器人静止时 Wrench 不一定为零。

Wrench 可能受到：

- Gravity
- Arm Pose
- Payload
- Tool
- Sensor Bias

影响。

因此优先使用：

Current Wrench - Baseline Wrench

而不是仅根据绝对 Wrench 判断碰撞或接触。

阈值必须来自：

实机 Baseline
→ 重复采样
→ 小步测试

不能随意设定。

---

# 19. G2 + YOLO 特定规则

视觉链路分层验证：

RGB
→ YOLO
→ Depth
→ Camera XYZ
→ TF
→ Base XYZ
→ Stability
→ Motion

YOLO负责：

- Detection
- Bounding Box
- Confidence

OpenCV可以负责：

- Contour
- Long Axis
- Yaw

两者不要混在一起判断问题。

运动前必须检查：

- Depth Valid
- TF Valid
- Table Height
- Workspace
- Target Stability

固定关节路径用于安全预定位。

局部笛卡尔运动用于视觉精修。

---

# 20. G2 + O10 特定规则

O10开发顺序：

Single Joint
→ Multiple Joint
→ Visible Motion
→ Hand Pose
→ PreGrasp
→ Contact
→ Grasp

不能直接从单关节测试跳到完整抓取。

O10 状态必须使用 GDK 4.1.5 已确认的真实接口。

robot.get_joint_states()

和：

robot.get_end_state()

不能混淆。

---

# 21. 料盆基本几何

目标塑料料盆：

上口约：

440 × 320 mm

底部约：

377 × 263 mm

高度：

约 100 mm

盆沿内宽：

约 12 mm

盆沿厚度：

约 1 mm

向下翻边：

约 8 mm

圆角半径：

约 50 mm

---

# 22. 料盆抓取基本策略

当前设计思想：

拇指进入盆内。

四指位于盆沿外侧。

利用向下翻边形成托扣。

不依靠过大的夹紧力保持整个料盆。

手型阶段：

OPEN
→ PREGRASP
→ CONTACT
→ GRASP

---

# 23. Tray视觉方案

第一阶段采用固定 Pick Zone。

人员或上游设备将 Tray 放到大致固定位置。

YOLO + Depth + TF 负责：

Tray X
Tray Y
Tray Z
Confidence
Stable

第一阶段：

不做底盘视觉 Servo 精确对位。

由双臂负责小范围位置补偿。

---

# 24. 程序交付要求

新程序优先直接生成完整 Python 文件。

不要让用户手工复制大段源码。

代码要求：

- 中文详细注释
- 面向 Python 初学者
- 不随意改变已经验证的运动逻辑
- 配置参数集中
- 主入口清晰
- finally 清理资源
- GDK正确释放

每次交付必须告诉用户：

1. 新文件名
2. 保存路径
3. 基于哪个程序
4. 修改了哪些内容
5. 程序是否会运动
6. 测试前条件
7. PyCharm具体测试输入顺序
8. 正常输出应该是什么
9. 哪些现象必须立即停止
10. 哪些报告需要返回用于下一步分析

---

# 25. 开发效率原则

用户希望提高程序开发速度。

优先：

一个程序覆盖一组相关验证。

减少重复的小程序和零散测试。

但是：

不能为了提高速度，把多个未经验证的高风险运动一次执行。

适合批量的内容：

- Read Only Probe
- Joint State
- TF
- End State
- Error Code
- Collision
- Motion State
- Configuration Check

高风险动作仍然分阶段执行。

---

# 26. 新聊天启动规则

以后即使使用全新普通聊天，用户只需要说：

继续 G2 + O10 项目。
基于 121_xxx.py 开发 122_xxx.py。

或者：

继续视觉项目。
基于 90_xxx.py 开发下一版本。

Copilot应该首先读取：

PROJECT_CONTEXT.md

对应的：

CURRENT_STATUS_VISION.md

或者：

CURRENT_STATUS_G2_O10.md

然后读取：

指定基线源码
→ 最新运行报告
→ GDK_SDK_4.1.5.md相关章节

之后再开始程序开发。

不需要用户重新复制完整历史聊天。