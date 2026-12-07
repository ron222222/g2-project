# CURRENT_STATUS.md
# G2 产品视觉抓取 - 右侧 O10 灵巧手迁移当前状态

最后更新：

2026-12-03

项目 ID：

g2_product_vision_grasp_o10

项目根目录：

C:\Users\lzhang295\OneDrive - kochind.com\OpEx\创新中心\具身智能\G2_Project\inverse_kinematicas-basice-grasping

---

## 1. 当前主目标

在原有 G2 + YOLO 产品视觉抓取系统基础上：

保留现有视觉识别、Depth、坐标转换、目标计算和机械臂运动框架，

将原来的：

OmniPicker / 夹爪

替换为：

右侧 OmniHand O10 灵巧手。

最终恢复完整的视觉引导产品抓取。

---

## 2. 当前主线位置

原系统：

YOLO
→ 产品识别
→ Stable
→ Depth
→ Camera XYZ
→ TF
→ Base XYZ
→ 抓取目标
→ G2 右臂
→ OmniPicker / 夹爪

当前迁移：

原视觉抓取系统
→ GDK 4.1.5
→ 确认实际 O10 硬件
→ O10 状态 / Joint 验证
→ O10 真机运动表征
→ O10 大角度 Open / Close
→ 产品抓取姿态
→ 回接原 YOLO 抓取主循环

---

## 3. 已确认：GDK 4.1.5 基础迁移

90 系列已经进入 GDK 4.1.5 迁移。

现有 Dry Run 证据证明：

- GDK 4.1.5 启动路径可运行
- 能读取机器人 / 末端相关信息
- Dry Run 模式可以执行
- 程序能够发现实际 O10 相关硬件

验证等级：

DRY_RUN_PASS

该结论不能扩大为：

- 完整抓取已经通过
- G2 真机机械臂运动已经完整验证
- O10 产品抓取已经通过
- 90 系列完整自动循环已经真机通过

---

## 4. 已确认：实际末端硬件发生变化

运行证据表明：

当前实际机器人右侧末端属于 O10 相关硬件，运行中识别到：

o10_t2

旧程序仍包含对原 OmniPicker / 夹爪配置的预期。

因此：

“原夹爪系统 → O10 灵巧手”

是目前的主要迁移边界。

---

## 5. 已确认：91 系列已经进入 O10 真机验证

目前已经进行了右侧 O10 的：

- Status 读取
- Joint State 读取
- Joint Order / Contract 判断
- Enable / Error 等状态检查
- 单关节和受控动作测试
- 可见的真机物理运动测试
- Open / Close 表征

因此：

不需要重新从“O10 是否存在”“能否读取 O10”开始开发。

---

## 6. O10 大角度 Open / Close 当前状态

目前不能写成：

“完整大角度 Open / Close 已经全流程验证完成”。

已知 v7 实机报告：

91_g2_right_o10_terminal_large_arc_v7_fixed_report_20261201_221806.txt

记录：

OPEN_STAGE_01 = PASS

OPEN_STAGE_02 = PASS

说明：

前两个 Opening Stage 已经完成执行并通过对应程序检查。

但是完整流程没有完成。

随后程序检测到：

非目标 Thumb ABAD 偏差约：

0.018154 rad

而程序配置 Hard Stop：

0.015 rad

因此触发：

HARD_BLOCKED

最终进度：

02 / 14

---

## 7. 对 v7 结果的正确解释

v7 的正确结论是：

PARTIALLY_VERIFIED + HARD_BLOCKED

不能写成：

FULL_SEQUENCE_VERIFIED

也不能写成：

“v7 完全失败”。

已经确认：

- 大角度 Opening 至少前两个阶段能够产生受控行为
- Safety Gate 实际能够阻止后续动作
- Thumb ABAD 出现超过阈值的非目标偏差

仍未确认：

- 完整 Open 全流程
- 完整 Close 全流程
- 最大安全开掌姿态
- 完整握拳姿态
- 全过程重复性
- 产品实际抓取能力

---

## 8. 后续 v7 Session

报告：

91_g2_right_o10_terminal_large_arc_v7_fixed_report_20261202_102223.txt

该 Session 停留在：

00 / 14

没有完成新的 Large Arc Motion Stage。

因此这份报告只能作为：

启动 / 状态 / Safety Check 证据。

不能作为：

Open / Close 已通过的证据。

---

## 9. v8 当前状态

当前发现源码：

91_g2_right_o10_terminal_large_arc_v8.py

当前验证等级：

CODE_EXISTS_NOT_VALIDATED

在没有找到对应真机运行报告或用户实际观察证据之前：

禁止将 v8 写成 VERIFIED。

---

## 10. 当前程序

当前优先核对程序：

91_g2_right_o10_terminal_large_arc_v8.py

状态：

CODE_EXISTS_NOT_VALIDATED

---

## 11. 当前技术问题

当前问题已经不是：

- 能不能 Import GDK
- 能不能发现 O10
- 能不能读取 Joint
- O10 会不会动

当前技术问题集中在：

如何获得足够大、稳定并符合安全边界的右 O10 Open / Close / Product Grasp 行为。

同时需要解释：

为什么 v7 中非目标 Thumb ABAD 出现约 0.018154 rad 的偏差。

可能原因需要实际证据区分，包括：

- O10 机构耦合
- 控制耦合
- Joint Mapping
- 状态回读行为
- 目标向量计算
- 实际非预期运动

在原因没有明确之前：

不要仅仅提高 0.015 rad Hard Stop 阈值来绕过 Safety Gate。

---

## 12. 当前开发决定

下一步不要立即生成：

v9
v10
v11

首先完成：

1. 读取 91_g2_right_o10_terminal_large_arc_v8.py
2. 对比 v7 当前真机报告
3. 明确 v8 相比 v7 修改了什么
4. 判断 v8 是否已经针对 Thumb ABAD / Safety Gate 问题做了合理处理
5. 如果 v8 设计正确，则优先测试 v8
6. 如果 v8 仍存在结构问题，再开发一个整合版后继程序

原则：

避免为了版本号而继续生产小版本。

---

## 13. 灵巧手表征停止条件

O10 Demo / Large Arc 开发不是无限继续。

当确认：

- Open 范围满足产品抓取前姿态
- Close / Grasp 范围满足产品抓取
- 关键 Joint 行为可预测
- Safety Gate 边界明确
- 重复执行稳定
- Release 行为可用

后：

停止继续扩展纯演示程序。

马上返回项目主线。

---

## 14. 回归主线后的开发任务

恢复：

原 90 系列 YOLO 抓取逻辑

保留：

YOLO
Depth
Stable Gate
Camera XYZ
TF
Base XYZ
产品目标计算
G2 右臂运动框架

替换：

旧 OmniPicker / Gripper 控制

为：

O10 Open / Prepare
→ O10 PreGrasp
→ O10 Product Grasp
→ Lift
→ Release

---

## 15. 当前尚未完成的最终集成

以下项目仍不能标记完成：

- O10 完整产品抓取姿态
- O10 抓取产品的实际可靠性
- G2 右臂 + O10 协同 PreGrasp
- YOLO 定位 + O10 真机抓取
- 抓取后 Lift
- Transfer
- Release
- 完整自动产品抓取循环

---

## 16. 不需要无理由重复的验证

除非：

- SDK 变化
- 硬件变化
- 当前运行结果冲突
- 代码架构变化要求重新验证

否则不要重新从头测试：

- GDK 4.1.5 是否可启动
- 是否存在 O10
- O10 Status 能否读取
- Joint State 能否读取
- O10 是否能够产生物理运动

应从：

“最新未验证边界”

继续。

---

## 17. 本文件禁止包含的另一项目状态

不得写入：

- dual_arm_grasping_blue_basin 当前状态
- 蓝色料盆识别状态
- 110～121 料盆/O10 双臂验证状态
- 200～204 料盆视觉状态
- TrayPose
- 料盆 TF Calibration
- 料盆 Stable Gate
- 头部 23.99°
- 双臂抓盆 PreGrasp

这些属于：

“双臂料盆视觉定位开发”。

---

## 18. 新 Session 启动方式

新 Copilot 聊天首先读取：

PROJECT_CONTEXT.md
CURRENT_STATUS.md
VERIFIED_TESTS.md

然后读取：

91_g2_right_o10_terminal_large_arc_v8.py

以及最新相关 Report。

涉及 GDK 接口问题时：

再读取：

GDK_SDK_4.1.5.md

不要重新导入完整历史聊天作为主要上下文。

---

## 19. 状态过期规则

如果项目目录中存在：

比本文件更新日期更晚的：

- 源程序
- 真机 Report
- JSON 报告
- 用户确认的测试结果

则：

CURRENT_STATUS.md = 可能过期

必须优先检查新的实际证据。

不能因为本 MD 写了某个结论，就覆盖更新的真机结果。