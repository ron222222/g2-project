# Current Status - G2 + YOLO Vision Grasping

更新时间：2026-12-01

项目：

G2 + YOLO 视觉识别、抓取、搬运项目

项目目录：

inverse_kinematicas-basice-grasping

---

# 1. 当前目标

当前完整技术路线：

YOLO识别
→ 产品中心/Bounding Box
→ OpenCV产品长轴/Yaw
→ Depth
→ Camera XYZ
→ TF
→ Base XYZ
→ Stable Gate
→ 安全关节路径预定位
→ XY粗对准
→ 姿态调整
→ XY精修
→ PreGrasp
→ Grasp
→ Lift
→ Waist Turn
→ Release
→ Return

目标是形成可以稳定重复运行的完整抓取循环。

---

# 2. 当前环境

Ubuntu

ROS 2 Humble

Python：

/usr/bin/python3.10

当前 GDK：

agibot_gdk 4.1.5

历史主要抓取程序最初基于：

GDK 2.6.3

因此所有旧程序进入当前环境前都必须进行 GDK 4.1.5 接口核对。

---

# 3. 项目路径

Windows：

C:\Users\lzhang295\OneDrive - kochind.com\OpEx\创新中心\具身智能\G2_Project\inverse_kinematicas-basice-grasping

Ubuntu：

/home/isaac-workstation/g2-project/inverse_kinematicas-basice-grasping

---

# 4. GDK官方资料

G2_Project 根目录已经存在：

GDK_SDK_4.1.5.md

涉及 GDK API 时必须先查询该文件。

---

# 5. 当前后期基线

当前后期程序包括 86 / 88 / 89 / 90 系列。

当前已经出现 GDK 4.1.5 迁移版本：

90_g2_pick_wait_until_product_stable_full_yolo_gdk415_ultra_teaching_zh.py

继续开发前需要读取该文件真实源码确认：

1. 是否完全独立。
2. 是否仍调用 86 / 88 / 89。
3. GDK 4.1.5 修改是否完整。
4. YOLO模型实际路径。
5. Stability参数。
6. Motion Gate。
7. 教学注释是否仅增加注释而没有改变运动逻辑。

不能仅根据文件名认为它已经完成全部 GDK 4.1.5 实机验证。

---

# 6. 已验证视觉能力

历史开发已经完成或验证：

- Head RGB
- Head Depth
- Pixel Depth
- Camera XYZ
- TF
- Base XYZ
- Table Height检查
- TCP实时读取
- YOLO product识别
- Bounding Box
- OpenCV产品长轴估计
- 多帧产品位置统计

---

# 7. 历史 HeadDepth 内参

历史使用：

fx = 312.660949707
fy = 312.660949707
cx = 318.5
cy = 201.0

注意：

这些是历史实机参数。

在 GDK 4.1.5 当前环境继续正式使用前，应该再次从当前设备或配置中确认。

---

# 8. 已验证运动能力

历史已经成功完成：

HOME
→ WAYPOINT_1
→ WAYPOINT_2

并确认：

右臂 control_group=1 时使用右臂对应 7 个关节。

历史还完成：

WAYPOINT_1
→ Head Joint低头

其中：

idx13_head_joint3

正方向约 +20° 对应低头方向。

---

# 9. 已验证完整抓取流程

历史测试已经完成：

WAYPOINT_2
→ YOLO
→ Depth
→ TF
→ 产品XYZ
→ XY高位对准
→ PreGrasp
→ Open Gripper
→ Descend
→ Close Gripper
→ Lift

历史实机已经出现成功抓取产品并抬升约 10 cm 的结果。

后续版本进一步加入：

- 产品方向识别
- Gripper Yaw对齐
- Waist运动
- Release
- Return
- Multi Cycle

历史报告中已经出现连续 3 个循环稳定完成的情况。

---

# 10. 主要版本脉络

47：
VR姿态只读记录。

48：
早期 Waypoint + YOLO 抓取版本。
曾出现右臂错误传入14关节的问题。

49：
修复 control_group=1 只传右臂7关节。

50：
关节路径 + YOLO + 动态抓取 + Lift。

51：
长路径自动分段，降低通信 Timeout。

52：
WAYPOINT_2执行YOLO，成功抓取并抬升。

53：
加入产品长轴及夹爪方向对齐。

57：
确认 Head Joint正方向约20°为低头。

63：
完整抓取流程取得关键成功。

74–78：
继续开发 Waist、Vertical Pose、TCP Anchor、Fallback等能力。

86：
后期底层抓取逻辑基线之一。

88：
多循环逻辑基线之一。

89：
全程YOLO显示与界面包装层之一。

90：
增加等待产品稳定后才开始抓取。

当前：

开始向 GDK 4.1.5 正式迁移。

---

# 11. 90版稳定判断历史设计

历史参数：

STABILITY_BATCHES_REQUIRED = 3

MAX_STABLE_Z_RANGE_M = 0.015

MAX_STABLE_XY_STD_M = 0.005

MAX_STABLE_YAW_SPREAD_DEG = 6.0

STABILITY_WAIT_TIMEOUT_S = 120

设计目的：

避免放置产品的手仍在画面中时机器人立即开始抓取。

避免 Depth刷新造成错误Z值。

要求产品连续多个检测批次保持稳定后再进入运动流程。

这些参数是历史工程值。

GDK 4.1.5重新运行后应保存实际统计结果，再决定是否需要调整。

---

# 12. 历史关键Z参数

曾使用：

PREGRASP_ABOVE_PRODUCT_M = 0.120

GRASP_ABOVE_PRODUCT_M = 0.045

MIN_TCP_ABOVE_TABLE_M = 0.005

MAX_PRODUCT_Z_RANGE_M = 0.012

这些必须从当前90版本真实源码再次核对。

不能只根据本文件复制到新程序。

---

# 13. 当前主要技术风险

## GDK 2.6.3 → 4.1.5

这是当前最重要的软件风险。

必须重新确认：

- Robot
- Motion Control
- End Effector
- Camera
- TF
- Enum
- Return Type
- Error Handling

程序可以 import 成功不代表 Motion API 已经完全兼容。

---

## 姿态调整与TCP漂移

历史开发中出现过：

- Orientation调整导致TCP漂移。
- 某些段漂移累计。
- 姿态误差过大。
- Hard Limit触发。
- 某些产品方向导致姿态调整发散。

因此后续必须继续监控：

TCP Drift
Orientation Error
Soft Limit
Hard Limit

不能通过简单放宽 Hard Limit 强行运行。

---

## 产品长轴与Gripper方向

需要继续确认：

Gripper真实长轴对应 TCP X 还是 TCP Y。

还需要确认：

Product Long Axis
→ Gripper Target Yaw

之间是否存在固定 Offset。

---

## YOLO模型

历史曾出现：

Validation Label为空

导致：

Precision = 0
Recall = 0
mAP = 0

也曾出现：

best.pt实际目录

与程序假定目录不一致。

因此下一版必须读取当前实际模型路径，不能猜测。

---

# 14. 当前验证状态

RGB：

历史已验证。

Depth：

历史已验证。

TF：

历史已验证。

YOLO Product Detection：

已建立。

Product Long Axis：

已实现，仍需继续提高鲁棒性。

HOME/WP1/WP2：

历史已验证。

PreGrasp：

历史已验证。

Grasp：

历史成功。

Lift：

历史成功。

Waist Turn：

后期版本已开发和测试。

Release：

后期版本已开发。

Multi Cycle：

历史报告存在3循环成功。

Product Stable Gate：

已经形成90版方案。

GDK 4.1.5完整迁移：

尚不能认为完整 VERIFIED，需要重新进行全链路确认。

---

# 15. 下一阶段推荐顺序

## Stage A - Source Audit

不运动机器人。

读取：

90 GDK 4.1.5程序

然后：

列出全部 GDK调用
→ 对照 GDK_SDK_4.1.5.md
→ 核对函数签名
→ 核对 Enum
→ 核对返回值
→ 核对依赖
→ 核对模型路径

---

## Stage B - GDK 4.1.5 Read Only Probe

一次程序批量检查：

GDK Init

Robot

Joint State

Error Code

Motion State

Collision

Camera

HeadColor

HeadDepth

Camera Intrinsics

TF

Right Arm TCP

YOLO Model Load

YOLO Single Frame

整个阶段：

NO MOTION

---

## Stage C - Dry Run

运行完整视觉流程：

YOLO
→ Stable
→ XYZ
→ Yaw
→ PreGrasp Target
→ Grasp Target
→ Lift Target

但是：

MOVEMENT_ENABLED = False

只输出计划动作。

---

## Stage D - 恢复真机动作

分阶段：

HOME/WP1/WP2

→ Head Motion

→ Vision

→ High XY Alignment

→ Orientation

→ PreGrasp

→ Grasp

→ Low Lift

→ Waist

→ Release

→ Return

最后再恢复：

Multi Cycle

---

# 16. 下一次开发所需资料

继续视觉项目时优先读取：

1. 当前90 GDK 4.1.5程序。
2. 最新运行报告。
3. 当前YOLO模型路径。
4. GDK_SDK_4.1.5.md。
5. 当前机器人是否处于已知安全姿态。

之后再生成下一版本。