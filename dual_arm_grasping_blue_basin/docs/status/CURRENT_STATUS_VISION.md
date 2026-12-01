# Current Status - Dual-Arm Tray Vision Branch

- **更新时间：** 2026-12-01
- **当前项目：** `dual_arm_grasping_blue_basin`
- **文档位置：** `docs/status/CURRENT_STATUS_VISION.md`
- **当前交付物：** 稳定的 `TrayPose`
- **职责边界：** 视觉分线不控制底盘、双臂或 OmniHand O10

---

# 1. 新旧项目身份拆分

本文件同时记录“历史能力来源”和“当前开发分线”，二者不能混为同一项目。

| 身份 | 项目 | 作用 | 当前定位 |
|---|---|---|---|
| Historical Source Project | `inverse_kinematicas-basice-grasping` | 已验证的右单臂视觉抓取能力来源 | 只作为视觉算法、参数和工程经验的参考来源，不作为当前双臂项目身份 |
| Current Vision Branch | `dual_arm_grasping_blue_basin` | 当前双臂料盆视觉分线 | 按 201～204 开发并交付 `TrayPose` |

能力继承关系：

```text
Historical Source Project
inverse_kinematicas-basice-grasping
        ↓ 复用已经验证的能力
YOLO + Depth + Camera→base_link TF + Stable Gate
        ↓ 适配当前项目并重新验证
Current Vision Branch
dual_arm_grasping_blue_basin
        ↓
201 → 202 → 203 → 204 → TrayPose
```

必须遵守：

1. 旧项目的成功记录不等于当前项目已经完成验证。
2. 旧项目中的单臂、夹爪、底盘、腰部和完整抓取流程不直接迁入当前视觉分线。
3. 可复用的是经过验证的视觉能力与工程方法；所有设备参数、路径、接口和阈值必须在当前环境重新核对。
4. 当前视觉分线只负责感知结果，不发送任何运动命令。

---

# 2. 历史能力来源：inverse_kinematicas-basice-grasping

历史项目的完整链路曾包含：

```text
YOLO Detection
→ Bounding Box / Product Long Axis
→ Depth
→ Camera XYZ
→ Camera→base_link TF
→ Base XYZ
→ Stable Product Gate
→ 单臂 PreGrasp / Grasp / Lift / Waist Turn / Release / Return
```

当前项目只继承其中的视觉能力：

- Head RGB
- Head Depth
- Pixel Depth
- Camera XYZ
- Camera→base_link TF
- Base XYZ
- YOLO product detection
- Bounding Box
- OpenCV 产品长轴估计的历史方法
- 多帧位置统计
- Stable Product Gate 的历史设计
- Table Height、TCP 实时读取等诊断经验

以下历史能力不属于当前视觉分线交付范围：

- 单臂或双臂运动
- Gripper / O10 控制
- Waist Turn
- Release / Return
- Multi Cycle
- 底盘视觉 Servo 或底盘运动

---

# 3. 历史项目环境与路径

历史项目目录：

```text
inverse_kinematicas-basice-grasping
```

历史 Windows 路径：

```text
C:\Users\lzhang295\OneDrive - kochind.com\OpEx\创新中心\具身智能\G2_Project\inverse_kinematicas-basice-grasping
```

历史 Ubuntu 路径：

```text
/home/isaac-workstation/g2-project/inverse_kinematicas-basice-grasping
```

历史主要程序最初基于 GDK 2.6.3，后期出现 GDK 4.1.5 迁移版本。历史代码可以作为审计对象，但不能因文件名包含 `gdk415` 就认定已在当前项目完整验证。

---

# 4. 历史已验证事实与参数

## 4.1 视觉能力

历史开发已经完成或验证：

- Head RGB / Head Depth
- Pixel Depth
- Camera XYZ
- Camera→base_link TF
- Base XYZ
- YOLO product detection
- Bounding Box
- OpenCV 产品长轴估计
- 多帧产品位置统计
- Stable Product Gate

## 4.2 HeadDepth 历史内参

```text
fx = 312.660949707
fy = 312.660949707
cx = 318.5
cy = 201.0
```

这些是历史实机参数。当前项目正式使用前必须从当前设备或配置重新读取，不得直接复制为当前标定结果。

## 4.3 Stable Gate 历史参数

```text
STABILITY_BATCHES_REQUIRED = 3
MAX_STABLE_Z_RANGE_M = 0.015
MAX_STABLE_XY_STD_M = 0.005
MAX_STABLE_YAW_SPREAD_DEG = 6.0
STABILITY_WAIT_TIMEOUT_S = 120
```

历史设计目的：

- 避免人员放置物体时机器人过早进入后续流程。
- 降低 Depth 刷新或异常值造成的错误 Z。
- 要求连续多个检测批次保持稳定。

这些参数只属于历史工程基线。当前 204 必须保存真实料盆统计结果后重新确定阈值。

## 4.4 历史关键 Z 参数

```text
PREGRASP_ABOVE_PRODUCT_M = 0.120
GRASP_ABOVE_PRODUCT_M = 0.045
MIN_TCP_ABOVE_TABLE_M = 0.005
MAX_PRODUCT_Z_RANGE_M = 0.012
```

这些值属于历史单臂抓取程序，不是当前视觉分线的运动参数，也不得复制为双臂/O10 的目标值。

---

# 5. 历史版本脉络（仅用于 Source Audit）

- 47：VR 姿态只读记录。
- 48：早期 Waypoint + YOLO 抓取版本；曾出现右臂错误传入 14 关节的问题。
- 49：修复 `control_group=1` 只传右臂 7 关节。
- 50：关节路径 + YOLO + 动态抓取 + Lift。
- 51：长路径自动分段，降低通信 Timeout。
- 52：在 WAYPOINT_2 执行 YOLO，历史上成功抓取并抬升。
- 53：加入产品长轴及夹爪方向对齐。
- 57：确认历史 Head Joint 正方向约 20° 为低头。
- 63：历史完整抓取流程取得关键成功。
- 74～78：继续开发 Waist、Vertical Pose、TCP Anchor、Fallback 等能力。
- 86：后期底层抓取逻辑基线之一。
- 88：多循环逻辑基线之一。
- 89：全程 YOLO 显示与界面包装层之一。
- 90：增加等待产品稳定后才开始抓取，并出现 GDK 4.1.5 迁移版本。

当前审计如需复用，应读取 90 系列真实源码并确认：

1. 是否完全独立，还是仍调用 86 / 88 / 89。
2. GDK 4.1.5 修改是否完整。
3. YOLO 模型实际路径。
4. Stability 参数和 Motion Gate。
5. 教学注释是否只增加注释而未改变运动逻辑。

---

# 6. 当前项目：dual_arm_grasping_blue_basin

当前项目根目录：

```text
dual_arm_grasping_blue_basin
```

Windows：

```text
C:\Users\lzhang295\OneDrive - kochind.com\OpEx\创新中心\具身智能\G2_Project\dual_arm_grasping_blue_basin
```

Ubuntu 目标路径（待工作站实际核对）：

```text
/home/isaac-workstation/g2-project/dual_arm_grasping_blue_basin
```

当前环境：

- Ubuntu
- ROS 2 Humble
- Python：`/usr/bin/python3.10`
- GDK：`agibot_gdk 4.1.5`

GDK 权威资料：

```text
PROJECT_ROOT/docs/reference/GDK_SDK_4.1.5.md
```

涉及 Camera、TF、返回类型、Enum、Error Handling 或其他 GDK API 时，必须先核对该文档。

---

# 7. 当前视觉分线开发编号

## 201 — Tray YOLO Detection

职责：

- 读取 Head RGB。
- 加载当前项目确认过的 YOLO 模型。
- 只输出料盆检测结果和置信度。
- 第一版只使用一个类别：`tray`。

最低输出：

```text
bbox
center_pixel
confidence
class_id / class_name
frame_timestamp
```

不得在 201 中发送底盘、机械臂或 O10 命令。

## 202 — Tray Depth XYZ

职责：

- 接收 201 的检测结果。
- 读取与 RGB 对齐的 Depth。
- 选择并记录有效深度统计方法。
- 将像素中心/有效区域转换为 Camera XYZ。

最低输出：

```text
camera_x
camera_y
camera_z
depth_valid
depth_statistics
frame_timestamp
```

历史内参不能直接当作当前内参；必须读取当前设备或配置。

## 203 — Camera→base_link XYZ

职责：

- 接收 202 的 Camera XYZ。
- 查询当前机器人实际 TF。
- 转换为 `base_link` 下的 Tray XYZ。
- 记录 TF frame、时间戳和异常状态。

最低输出：

```text
base_x
base_y
base_z
tf_valid
source_frame
target_frame = base_link
frame_timestamp
```

不得使用历史 OmniPicker TCP offset 代替当前 TF。

## 204 — Stable Gate

职责：

- 对连续帧 `base_link` Tray XYZ 和 confidence 做统计。
- 拒绝无效 Depth、无效 TF、低置信度或明显跳变。
- 仅在满足稳定条件时输出 `stable = true`。
- 保存用于调整阈值的统计结果。

历史阈值可以作为初始参考，但必须依据当前料盆数据重新验证。

---

# 8. 当前统一交付接口：TrayPose

```yaml
TrayPose:
  x: float          # m, base_link
  y: float          # m, base_link
  z: float          # m, base_link
  confidence: float
  stable: bool
```

建议诊断字段（不改变最小接口时可写入日志或扩展消息）：

```yaml
  timestamp: float
  source_frame: string
  depth_valid: bool
  tf_valid: bool
  sample_count: int
  xyz_deviation_m: float
  reject_reason: string
```

`TrayPose` 是当前视觉分线的最终交付边界。抓取策略、双臂运动和 O10 手型由当前项目中的控制主线负责。

---

# 9. 第一阶段工程假设

- 人员或上游设备将料盆放置在固定 Pick Zone。
- 料盆长边基本摆正。
- 第一版 YOLO 只检测一个类别：`tray`。
- 第一版输出 XYZ、confidence 和 stable。
- 暂不要求完整 6D Pose。
- 暂不要求 Segmentation。
- 暂不进行复杂 Yaw 估计。
- 暂不进行底盘视觉 Servo。
- 双臂控制线负责后续 Small Position Compensation。

料盆历史/当前工程尺寸记录：

```text
上口约 440 × 320 mm
底部约 377 × 263 mm
高度约 100 mm
圆角约 R50 mm
```

尺寸必须在需要用于模型或几何 Gate 前再次核对实物。

---

# 10. 当前职责边界

视觉分线负责：

```text
Head RGB
→ YOLO Tray Detection
→ Depth
→ Camera XYZ
→ Camera→base_link TF
→ Stable Gate
→ TrayPose
```

视觉分线不负责：

- 底盘定位、视觉 Servo 或底盘运动
- 双臂 PrePosition / Approach / Contact / Lift / Transport
- O10 OPEN / PREGRASP / CONTACT / GRASP / Release
- 载荷验证
- 碰撞恢复
- 自动循环

即使 `stable = true`，也只表示感知结果满足稳定条件，不表示抓取安全、路径安全或允许运动。

---

# 11. 当前验证状态

| 项目 | 状态 | 说明 |
|---|---|---|
| 历史 Head RGB / Depth | HISTORICALLY VERIFIED | 来自旧单臂项目，当前环境需重新探测 |
| 历史 Camera→base_link TF | HISTORICALLY VERIFIED | 可复用方法，不复用未经核对的固定值 |
| 历史 YOLO Product Detection | HISTORICALLY VERIFIED | 当前需切换/确认 tray 模型与路径 |
| 历史 Stable Product Gate | HISTORICALLY VERIFIED | 参数只作为初始参考 |
| 201 Tray YOLO Detection | NOT YET VERIFIED | 当前分线待开发/验证 |
| 202 Tray Depth XYZ | NOT YET VERIFIED | 当前分线待开发/验证 |
| 203 Camera→base_link XYZ | NOT YET VERIFIED | 当前分线待开发/验证 |
| 204 Stable Gate | NOT YET VERIFIED | 当前分线待开发/验证 |
| TrayPose integration | NOT YET VERIFIED | 只做接口集成，不触发运动 |

不得把历史项目的 VERIFIED 状态直接写成当前 201～204 的 VERIFIED。

---

# 12. 当前主要技术风险

## GDK 2.6.3 → 4.1.5

历史代码中的 Camera、TF、Enum、返回类型和错误处理必须按 GDK 4.1.5 重新核对。程序能够 import 不代表接口或运行行为已经兼容。

## YOLO 模型与标签

历史上曾出现 Validation Label 为空导致 Precision、Recall 和 mAP 为 0，也曾出现 `best.pt` 实际目录与程序假定目录不一致。当前 201 必须打印并记录实际模型路径、类别表和加载结果。

## Depth 与内参

历史内参和历史深度统计方法只能作为参考。当前 202 必须确认 RGB/Depth 对齐、有效深度区域、单位、异常值过滤和实时内参。

## TF 与时间同步

当前 203 必须记录 source frame、target frame、时间戳和 TF 有效性。不得用固定 TCP offset 或历史 TF 数值替代实时 TF。

## Stable Gate 误判

当前 204 必须区分：无检测、低置信度、Depth 无效、TF 无效、样本不足和位置波动超限，不能只返回一个模糊的失败状态。

---

# 13. 推荐开发顺序

## Stage A — Historical Source Audit

只读历史 90 系列源码和报告，提取：

- Head RGB / Depth 获取方法
- 模型加载与推理逻辑
- 像素到 Camera XYZ 的计算
- Camera→base_link TF 查询
- 多帧统计和 Stable Gate
- 所有 GDK 4.1.5 调用点

本阶段不运动机器人。

## Stage B — Current GDK 4.1.5 Read-Only Probe

一次性检查：

```text
GDK Init
Camera
HeadColor
HeadDepth
Camera Intrinsics
TF
YOLO Model Load
YOLO Single Frame
```

本阶段必须 `NO MOTION`。

## Stage C — 201

完成单帧 tray detection、模型路径记录、类别确认和可视化/日志。

## Stage D — 202

完成有效 Depth 统计与 Camera XYZ，只输出数据，不运动。

## Stage E — 203

完成 Camera→base_link XYZ，记录 frame 和时间戳，只输出数据，不运动。

## Stage F — 204

完成多帧统计、稳定判定、拒绝原因和阈值报告。

## Stage G — TrayPose Integration Dry Run

将 `TrayPose` 交给双臂/O10 主线，但保持所有运动禁用；只验证接口、单位、坐标系和数据时序。

---

# 14. 下一次开发所需资料

继续当前视觉分线时优先读取：

1. `docs/status/CURRENT_STATUS_VISION.md`
2. 历史 90 系列 GDK 4.1.5 程序真实源码
3. 历史最新运行报告
4. 当前 YOLO tray 模型路径与类别表
5. `docs/reference/GDK_SDK_4.1.5.md`
6. 当前机器人 Camera 和 TF frame 信息
7. 当前 201～204 的实际源码和最新输出（存在后）

安全要求：诊断和首轮集成只允许 Read Only，不发送底盘、双臂、腰部、夹爪或 O10 运动命令。
