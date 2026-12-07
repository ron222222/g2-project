# VERIFIED_TESTS.md
# 双臂蓝色料盆视觉定位与抓取项目验证记录

项目 ID：

dual_arm_grasping_blue_basin

项目根目录：

C:\Users\lzhang295\OneDrive - kochind.com\OpEx\创新中心\具身智能\G2_Project\dual_arm_grasping_blue_basin

---

## 1. 证据规则

本文件只记录本项目的验证结果。

另一个项目：

inverse_kinematicas-basice-grasping

中的验证结论不能直接复制到这里。

统一证据等级：

- STATIC_CHECKED
- DRY_RUN_PASS
- READ_ONLY_HARDWARE_PASS
- COMMAND_ACCEPTED
- PHYSICAL_MOTION_OBSERVED
- PARTIALLY_VERIFIED
- FULL_SEQUENCE_VERIFIED
- HARD_BLOCKED
- FAILED
- CODE_EXISTS_NOT_VALIDATED
- SUPERSEDED

API 接受命令不等于真实运动。

真实运动发生不等于完整抓取通过。

---

# TEST-BASIN-001
## 112 零增量 HOLD

程序：

112 系列零增量 HOLD 程序

硬件：

G2 / O10 对应测试侧

测试类型：

零增量保持测试

证据等级：

FULL_SEQUENCE_VERIFIED

结果：

在该程序定义的零增量 HOLD 范围内通过。

已经确认：

- 程序能够读取当前状态；
- 零增量目标不会产生预期外的大幅运动；
- 基础命令流程具备继续做小幅受控测试的条件。

没有确认：

- 所有关节运动；
- 料盆抓取；
- 双臂运动；
- 大角度 Open / Close。

重新测试条件：

- GDK 版本变化；
- 硬件变化；
- Joint Contract 变化；
- 状态读取结果冲突。

---

# TEST-BASIN-002
## 113 左 O10 食指 PIP 负方向小幅运动

程序：

113 系列左 O10 单关节程序

硬件侧：

左 O10

目标关节：

食指 PIP

目标增量：

约 -0.020 rad

证据等级：

PHYSICAL_MOTION_OBSERVED

结果：

PASS，在该小幅单关节动作范围内通过。

已经确认：

- 对应命令能够产生预期方向的可见动作；
- 小幅动作测试流程可用。

没有确认：

- 大角度范围；
- 负载条件；
- 料盆接触；
- 重复精度；
- 其他关节。

---

# TEST-BASIN-003
## 114 左 O10 食指 PIP 正方向小幅运动

程序：

114 系列左 O10 单关节程序

硬件侧：

左 O10

目标关节：

食指 PIP

目标增量：

约 +0.020 rad

证据等级：

PHYSICAL_MOTION_OBSERVED

结果：

PASS，在该小幅单关节动作范围内通过。

已经确认：

- 正方向受控动作可观察；
- 与 113 共同形成该关节双方向的小范围基础证据。

没有确认：

- 完整关节行程；
- 产品或料盆抓取姿态；
- 多关节协同；
- 左右手一致性。

---

# TEST-BASIN-004
## 115 / 116 响应表征及多关节测试

程序：

115 / 116 系列

硬件侧：

左 O10

测试类型：

Joint 响应表征及多关节验证

证据等级：

PARTIALLY_VERIFIED

已经确认：

- 开始从单关节小幅测试进入响应表征和多关节验证；
- 部分 Joint 命令具有可用证据。

没有确认：

- 全部 Joint 均已完成；
- 所有 Joint Mapping 均正确；
- 完整料盆抓取手型；
- 负载条件下的表现。

---

# TEST-BASIN-005
## 116 v2 idx42 无名指 PIP 异常

程序：

116 v2

硬件侧：

左 O10

目标：

idx42 对应的无名指 PIP

命令增量：

约 -0.010 rad

证据等级：

FAILED / INVESTIGATION_REQUIRED

观察结果：

API 接受了命令，但没有观察到预期物理运动。

已经确认：

- 命令发送链路至少未立即报拒绝；
- 该测试没有获得预期动作证据。

不能确认：

- idx42 映射正确；
- 目标向量对应正确关节；
- 物理关节确实没有任何变化；
- 是否存在耦合或可见性问题；
- 是否需要更大增量。

安全要求：

不得仅因为没有观察到运动，就直接放大动作范围。

应先核对：

- Joint Name
- Joint Index
- Joint Order
- Before / Target / After
- API 返回值
- 实际报告
- 视频或观察角度

---

# TEST-BASIN-006
## 120 Safety Gate

程序：

120 系列

硬件侧：

左 O10 / Tray PreGrasp 相关验证

证据等级：

HARD_BLOCKED

结果：

安全逻辑阻断后续执行。

正确解释：

HARD_BLOCKED 表明 Safety Gate 生效。

它不等于：

- 程序无价值；
- PreGrasp 已验证；
- 可以直接放宽阈值继续。

后续处理：

由 121 对相关 Thumb ABAD 或阈值行为进行进一步表征。

---

# TEST-BASIN-007
## 121 Thumb ABAD 阈值表征

程序：

121 系列

硬件侧：

左 O10

测试目标：

Thumb ABAD 响应或安全阈值表征

证据等级：

PARTIALLY_VERIFIED

已经确认：

- 已进入针对 120 阻断原因的专门表征阶段。

没有确认：

- 最终安全阈值已经冻结；
- Tray PreGrasp 已通过；
- 左 O10 完整抓盆手型已通过；
- 该结果可以直接复制到右 O10。

后续要求：

必须根据对应运行报告更新实际：

- 目标值
- 实测值
- 非目标漂移
- Soft Limit
- Hard Stop
- 是否允许进入 Tray PreGrasp

---

# TEST-BASIN-008
## 203 Camera → Base A/B/C 标定

程序：

203_g2_tray_camera_to_base_v2.py

对象：

蓝色料盆

测试流程：

A：静止

B：向下移动约 50 mm

C：向左移动约 50 mm

证据等级：

PARTIALLY_VERIFIED / REPORT_PENDING

目前已知观察：

料盆先向下移动约 50 mm，再向左移动约 50 mm。

仍需确认：

- 程序是否正确标记 A/B/C；
- Camera XYZ 是否按预期变化；
- Base XYZ 方向是否正确；
- 50 mm 比例误差；
- 每阶段标准差；
- JSON 是否真实生成；
- JSON 保存到哪个绝对路径。

当前不能标记：

FULL_SEQUENCE_VERIFIED

升级为验证完成所需证据：

- 完整 PyCharm Console 输出；
- 自动生成 JSON；
- A/B/C 阶段统计；
- 位移向量；
- 50 mm 比例误差；
- Frame 与 TF 信息；
- 无明显漂移或方向错误。

---

## 2. 当前尚未完成验证的能力

以下能力不能写成 FULL_SEQUENCE_VERIFIED：

- 201 最终 YOLO 全场景稳定检测；
- 202 完整 Depth XYZ；
- 203 Camera → Base 完整标定；
- 204 Stable Gate；
- 稳定 TrayPose；
- 左右 O10 完整抓盆手型；
- 左右双臂 Tray PreGrasp；
- 双臂同步接近；
- 双手抓住盆沿；
- 双臂同步抬升；
- 料盆搬运；
- 放置和释放；
- 完整自动抓盆循环。

---

## 3. 不应重复的已通过基础测试

除非条件变化，否则不应重新从零开始：

- 112 零增量 HOLD；
- 113 左 O10 食指 PIP 负方向小幅动作；
- 114 左 O10 食指 PIP 正方向小幅动作；
- 基础 GDK 4.1.5 状态读取；
- 本项目头部视觉姿态 23.99° 的要求。

---

## 4. 新测试记录模板

每次新测试后追加：

```yaml
test_id:
date:
project_id: dual_arm_grasping_blue_basin
workstream:
program:
report:
hardware_side:
object:
test_type:
initial_state:
target:
actual_observation:
joint_before:
joint_target:
joint_after:
evidence_level:
result:
confirmed:
not_confirmed:
safety_events:
next_action:
repeat_only_if:
superseded_by: