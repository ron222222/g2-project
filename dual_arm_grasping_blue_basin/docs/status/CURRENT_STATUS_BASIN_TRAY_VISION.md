# CURRENT_STATUS_BASIN_TRAY_VISION.md
# 蓝色料盆项目 - 视觉定位详细状态

项目 ID：

dual_arm_grasping_blue_basin

工作流：

料盆视觉定位

当前状态：

ACTIVE

当前程序：

203_g2_tray_camera_to_base_v2.py

---

## 1. 视觉目标

在固定 Pick Zone 内稳定输出：

TrayPose

供后续双臂 PreGrasp 和抓取使用。

---

## 2. 开发阶段

视觉链路：

200 数据采集
→ 201 YOLO Detection
→ 202 Depth XYZ
→ 203 Camera → Base
→ 204 Stable Gate

当前阶段：

203 Camera → Base

---

## 3. 视觉前置姿态

执行找盆或视觉定位前：

头部调整到 23.99°。

采集过程中保持：

- 机器人静止；
- 头部姿态不变；
- 相机与 TF 正常；
- 料盆完整可见。

---

## 4. 203 当前测试流程

阶段 A：

料盆静止。

阶段 B：

料盆向下移动约 50 mm。

阶段 C：

料盆向左移动约 50 mm。

随后保持静止。

程序应计算：

- A 均值 / 标准差；
- B 均值 / 标准差；
- C 均值 / 标准差；
- A→B 位移向量；
- B→C 位移向量；
- 实际 50 mm 与计算位移的比例误差；
- Camera Frame；
- Base Frame；
- TF 状态；
- 有效样本数；
- 失败样本数。

---

## 5. 当前主要问题

需要确认：

JSON 报告是否真实写入 reports。

程序应打印：

- 报告绝对路径；
- 写入结果；
- 文件大小；
- 阶段数量；
- 有效样本数量。

报告不存在时：

不能让用户仅凭控制台手工整理所有数据。

应优先修复报告生成和路径问题。

---

## 6. 203 完成标准

满足以下条件才可标记为完成：

- 自动解析 Frame；
- Camera → Base 转换持续可用；
- A/B/C 阶段均成功；
- 坐标方向与实际移动一致；
- 50 mm 位移比例误差在可接受范围；
- 标准差满足后续 Stable Gate 需要；
- JSON 报告真实生成；
- 报告包含绝对路径；
- 报告能够复现本次测试结论。

---

## 7. 203 未完成前禁止的操作

不要提前：

- 宣布 TF 标定完成；
- 冻结 TrayPose；
- 开发完整自动抓盆；
- 将单帧位置直接用于双臂真机运动；
- 根据视觉结果直接下发双臂动作。

---

## 8. 204 目标

203 完成后开发：

204 Stable Gate

204 至少应检查：

- 连续帧数量；
- XYZ 均值；
- XYZ 标准差；
- Yaw 稳定性；
- YOLO 置信度；
- Depth 有效比例；
- Frame / TF 可用性；
- 丢帧；
- 异常跳变；
- Stable / Unstable 状态。

204 输出的 TrayPose 必须带质量状态。

---

## 9. 与双臂工作流的交付接口

视觉工作流只交付：

TrayPose + Quality Status

不直接执行：

- Arm Move
- O10 Move
- Base Move

双臂程序必须独立执行安全检查后，才能使用 TrayPose。