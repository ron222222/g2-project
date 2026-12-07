# CURRENT_STATUS.md
# 双臂蓝色料盆视觉定位与抓取项目当前状态

最后更新：

2026-12-03

项目 ID：

dual_arm_grasping_blue_basin

项目根目录：

C:\Users\lzhang295\OneDrive - kochind.com\OpEx\创新中心\具身智能\G2_Project\dual_arm_grasping_blue_basin

---

## 1. 当前项目目标

使用：

- 蓝色料盆 YOLO 识别
- Depth 三维定位
- Camera → base_link 坐标转换
- Stable Gate
- G2 左右机械臂
- 左右 OmniHand O10

实现蓝色料盆的双臂协同抓取。

---

## 2. 当前主工作流

当前主工作流：

料盆视觉定位

当前阶段：

203 Camera → Base 标定与验证

当前程序：

203_g2_tray_camera_to_base_v2.py

当前测试动作：

A：料盆静止

B：料盆向下移动约 50 mm

C：料盆向左移动约 50 mm

随后再次静止。

Current Program 状态：

需要通过程序输出及自动 JSON 报告确认最新修改后的实际运行结果。

---

## 3. 当前视觉开发链

视觉工作流：

200 数据采集
→ 201 YOLO 检测
→ 202 Depth XYZ
→ 203 Camera → Base
→ 204 Stable Gate
→ TrayPose

当前开发重点位于：

203 Camera → Base

目标是确认：

- Frame 自动解析
- Camera Frame
- Base Frame
- TF 可用性
- Camera XYZ 到 Base XYZ 的转换
- 50 mm 位移在输出坐标中的方向和比例
- A/B/C 阶段数据统计
- JSON 报告自动生成

---

## 4. 视觉前置条件

执行找盆或料盆视觉定位前：

机器人头部应调整到 23.99°。

后续运行视觉程序时，应在开始采集前确认：

- 头部已经到达该姿态
- 相机画面稳定
- 料盆完整进入 Pick Zone
- 相机和 TF 流正常

---

## 5. 203 v2 计划功能

203_g2_tray_camera_to_base_v2.py 应具备：

- Frame Auto-Resolve
- Calibration Probe
- A/B/C 阶段键盘标记
- 各阶段自动采集
- 每阶段均值
- 每阶段标准差
- 阶段间位移向量
- 50 mm 位移比例误差
- 自动 JSON 报告
- 控制台清晰打印报告位置

当前必须特别核对：

程序运行后是否真的在预期 reports 目录生成或更新 JSON。

不能只根据控制台显示“完成”就假定报告已经保存。

---

## 6. 203 当前未闭环问题

当前关键问题：

程序运行后，需要确认 JSON 报告是否真实生成在本项目对应 reports 目录。

需要排查的可能情况：

1. 程序没有进入 Report Writer；
2. 报告保存到其他工作目录；
3. PyCharm Working Directory 与项目目录不一致；
4. 输出文件名不是预期文件名；
5. 程序异常结束但控制台信息不明显；
6. 阶段数据不足，报告生成条件没有满足；
7. JSON 写入发生异常；
8. 程序仍在使用相对路径。

在确认报告真实存在前：

203 v2 不应标记为 FULL_SEQUENCE_VERIFIED。

---

## 7. 当前下一步

下一步只处理一件事：

完成 203_g2_tray_camera_to_base_v2.py 的 A/B/C 采集及 JSON 报告闭环。

完成条件：

- A/B/C 阶段都被程序识别；
- 每阶段有足够有效数据；
- 报告含均值和标准差；
- 报告含 A→B、B→C 位移向量；
- 报告含 50 mm 比例误差；
- JSON 真实保存在预期目录；
- 控制台打印准确的绝对路径；
- 报告可由 Copilot读取并分析。

---

## 8. 203 完成后的下一阶段

203 完成后进入：

204 Stable Gate

204 应使用经过验证的 Base 坐标和 TrayPose。

204 不能在 203 尚未确认坐标方向和比例时提前宣布完成。

---

## 9. O10 / 双臂工作流概况

O10 与双臂工作流已有以下基础证据：

- 112 零增量 HOLD 已通过真机测试；
- 113/114 对左 O10 食指 PIP 的约 -0.020 / +0.020 rad 单关节运动已有通过记录；
- 115/116 开始进入响应表征和多关节测试；
- 116 v2 中 idx42 无名指 PIP 的约 -0.010 rad 命令曾被 API 接受，但没有观察到预期物理运动；
- 120 曾出现 HARD_BLOCKED；
- 121 用于 Thumb ABAD 阈值或响应表征。

这些结果只代表各自测试范围。

不能推导为：

- 左 O10 全部关节已完成验证；
- 右 O10 已完成验证；
- 双臂已经可以抓取料盆；
- Tray PreGrasp 已经真机通过。

详细内容应记录在：

docs/status/CURRENT_STATUS_BASIN_DUAL_ARM_O10.md

---

## 10. 当前暂不继续扩展的分支

在 203 报告闭环之前，不建议同时扩大：

- 新的 O10 小版本
- 新的双臂 PreGrasp 程序
- 新的 204 小版本
- 完整自动抓盆程序
- 底盘视觉对位

原因：

当前必须先确保 Camera → Base 输出可以作为双臂目标的可信输入。

---

## 11. 当前未验证的最终能力

以下内容尚未完整验证：

- 203 Camera → Base 完整标定闭环
- 204 Stable Gate
- 稳定可靠的 TrayPose
- TrayPose 到左右 PreGrasp
- 左右机械臂同步 PreGrasp
- 左右 O10 适配料盆盆沿
- 双手建立稳定抓取
- 双臂同步抬升
- 搬运与释放
- 完整自动料盆抓取循环

---

## 12. 不需要重复的测试

除非出现环境或硬件变化，否则不要无理由重新测试：

- 112 零增量 HOLD
- 113/114 已完成的左 O10 食指 PIP 小幅动作
- 已确认的 GDK 4.1.5 基础状态读取
- 已确认的目标项目路径
- 视觉执行前头部 23.99° 的项目要求

应从最新未验证边界继续。

---

## 13. 项目隔离

本文件禁止包含：

- inverse_kinematicas-basice-grasping 的 Current Program
- 90/91 系列产品抓取状态
- 产品 YOLO 模型状态
- 右 O10 产品抓取姿态
- 产品 Stable Gate
- 产品抓取 PreGrasp

另一个项目的真实测试结果只能作为技术参考，不能成为本项目 VERIFIED 结论。

---

## 14. 新聊天启动方式

开始本项目的新 Copilot 聊天时依次读取：

1. G2_PROJECT_INDEX.md
2. PROJECT_CONTEXT.md
3. CURRENT_STATUS.md
4. docs/status/CURRENT_STATUS_BASIN_TRAY_VISION.md
5. 203_g2_tray_camera_to_base_v2.py
6. 最新 203 JSON/TXT 报告
7. 必要时读取 GDK_SDK_4.1.5.md

当前阶段不需要同时加载另一个产品抓取项目的状态文件。

---

## 15. 状态过期规则

如果以下文件的修改时间晚于本文件：

- 203 源程序
- 203 JSON 报告
- 203 TXT 报告
- 204 源程序
- 用户确认的最新真机结果

则本 CURRENT_STATUS.md 视为可能过期。

必须优先检查最新源码和报告。