# PROJECT_CONTEXT.md
# 智元 G2 产品 YOLO 视觉抓取 - OmniHand O10 灵巧手迁移项目

> 本文件定义项目长期不轻易变化的背景、边界、环境和开发原则。
> 本文件不是当前进度日志。
> 当前开发进度以 CURRENT_STATUS.md 为准。
> 真机验证结果以 VERIFIED_TESTS.md 为准。

---

## 1. 项目身份

项目 ID：

g2_product_vision_grasp_o10

项目名称：

智元 G2 产品 YOLO 视觉抓取 - OmniHand O10 灵巧手迁移

Windows 项目根目录：

C:\Users\lzhang295\OneDrive - kochind.com\OpEx\创新中心\具身智能\G2_Project\inverse_kinematicas-basice-grasping

Ubuntu 开发目录：

/home/isaac-workstation/g2-project/inverse_kinematicas-basice-grasping

主要开发环境：

- Ubuntu
- ROS 2 Humble
- Python：/usr/bin/python3.10
- agibot_gdk：4.1.5
- IDE：PyCharm

GDK 4.1.5 技术参考：

C:\Users\lzhang295\OneDrive - kochind.com\OpEx\创新中心\具身智能\G2_Project\GDK_SDK_4.1.5.md

---

## 2. 项目来源

本项目以原工作区聊天：

“智元 G2 机器人Yolo视觉抓取开发”

形成的程序和实际开发成果为基础。

原系统已经围绕智元 G2 建立产品视觉抓取流程，核心方向为：

相机
→ YOLO 产品识别
→ Depth 深度
→ 相机坐标 XYZ
→ TF / 坐标转换
→ base 坐标
→ 抓取目标点
→ G2 右臂运动
→ 原 OmniPicker / 夹爪
→ 产品抓取

后续开发进入 agibot_gdk 4.1.5 迁移阶段。

在真实机器人运行过程中确认：

原程序预期的末端执行器配置与当前机器人实际末端硬件不一致，当前右侧实际末端为 OmniHand O10 灵巧手相关硬件。

因此项目进入新的核心迁移阶段：

将原有“YOLO + G2 + 夹爪抓取”系统升级为：

YOLO
→ Depth
→ 坐标转换
→ G2 右臂
→ OmniHand O10 灵巧手
→ 产品抓取

---

## 3. 当前项目最终目标

最终目标不是单独开发一个“灵巧手演示程序”。

最终目标是：

保留原项目已经验证和可复用的：

- YOLO 产品识别
- Depth 深度处理
- 目标稳定性判断
- 相机三维坐标
- TF / 坐标转换
- Base 坐标计算
- 抓取目标计算
- G2 机械臂运动框架
- 原产品抓取业务逻辑

并将原来的：

OmniPicker / 传统夹爪控制

替换为：

右侧 OmniHand O10 灵巧手控制。

最终目标流程：

Camera
→ YOLO
→ Stable Gate
→ Depth
→ Camera XYZ
→ TF
→ Base XYZ
→ 抓取目标
→ G2 右臂 PreGrasp
→ O10 打开 / 抓取准备
→ G2 接近产品
→ O10 抓取
→ 安全抬升
→ 搬运
→ 释放
→ 完成产品视觉抓取循环

---

## 4. 开发主线原则

本项目属于：

“原成熟视觉抓取系统的末端执行器迁移与集成”

而不是：

“重新从零开发一个视觉抓取系统”。

因此开发时必须优先：

复用已验证旧能力
→ 确认 GDK 4.1.5 兼容性
→ 确认真实 O10 接口
→ O10 真机表征
→ 建立适合产品抓取的 O10 Open / PreGrasp / Grasp / Release
→ 替换旧夹爪逻辑
→ 回接原 YOLO 主循环
→ 完成视觉引导的 O10 真机抓取

没有新的证据证明旧视觉能力存在问题时，不应无理由重新开发：

- YOLO
- Depth
- TF
- 目标稳定性检测
- 原有坐标计算

---

## 5. 历史程序线

本项目存在长期历史程序序列。

大体包括：

47 ...
→ ...
→ 80 ...
→ 90 ...
→ 91 ...

其中：

### 47～90 系列

主要属于原产品视觉抓取系统的持续演进。

涵盖：

- Camera
- YOLO
- Depth
- 产品稳定检测
- 坐标转换
- G2 运动
- 抓取业务流程
- Teaching / Debug
- GDK 迁移

### 90 系列

属于原产品 YOLO 抓取主线的重要高层基线。

后期承担了：

agibot_gdk 2.6.3
→ agibot_gdk 4.1.5

迁移工作。

### 91 系列

主要进入：

右侧 OmniHand O10 灵巧手接口确认、运动表征以及 Open / Close / Grasp 姿态开发。

91 系列是主项目的“灵巧手迁移支线”。

它服务于最终集成。

它本身不是最终项目目标。

---

## 6. GDK 技术规则

当前统一使用：

agibot_gdk 4.1.5

新的程序不能再默认基于：

agibot_gdk 2.6.3

对于以下内容：

- API
- 字段
- 枚举
- 参数
- 返回值
- 控制模式
- Enable 条件
- 运动前置条件
- 错误状态
- O10 控制接口

禁止根据：

- API 名字
- 旧版本经验
- 一般机器人开发经验
- Copilot 猜测

直接得出结论。

信息确认优先级：

1. GDK_SDK_4.1.5.md / 官方 4.1.5 资料
2. 当前 Python Binding
3. 只读 Probe
4. 真机实际运行结果

如果文档、代码和真机结果发生冲突：

必须明确指出冲突。

不能静默选择其中一个。

---

## 7. Python 与 PyCharm 环境

统一运行解释器：

/usr/bin/python3.10

默认不使用项目 .venv。

程序应尽量支持：

PyCharm 中直接启动。

避免每次测试都要求用户：

- 输入很长的启动命令
- 手动 export 大量环境变量
- 反复修改 PyCharm Run Configuration

如果程序可以安全自动处理必要的 GDK 环境，应优先由程序完成。

---

## 8. 真机开发安全规则

所有可能产生真实机器人运动的程序必须采用分阶段验证。

推荐：

静态检查
→ Read Only Probe
→ Dry Run
→ 实时状态读取
→ Joint State
→ Error State
→ Collision / Motion State
→ 计算目标
→ 打印目标
→ 安全 Gate
→ 用户明确确认
→ 单次受控动作
→ 观察真机
→ 生成报告
→ 更新验证状态

必须区分：

程序运行成功

和：

真机功能验证成功。

以下情况不能等价：

API 返回成功 ≠ 真机运动成功

Command Accepted ≠ 实际达到目标

无 Exception ≠ 抓取成功

程序生成完成 ≠ 真机验证完成

Mock Pass ≠ 真机 Pass

---

## 9. 禁止的自动行为

未经明确开发设计，不得：

- 自动重复发送运动命令
- 自动绕过 Safety Gate
- 自动放大动作范围
- 自动 Reset Robot Error
- 自动继续执行 HARD_BLOCKED 后续动作
- 因第一次动作幅度小就自行扩大关节变化
- 将用户“观察到运动”扩大解释为“完整功能验证成功”

---

## 10. 标准验证状态

统一使用以下状态：

STATIC_CHECKED

DRY_RUN_PASS

READ_ONLY_HARDWARE_PASS

COMMAND_ACCEPTED

PHYSICAL_MOTION_OBSERVED

PARTIALLY_VERIFIED

FULL_SEQUENCE_VERIFIED

FAILED

HARD_BLOCKED

CODE_EXISTS_NOT_VALIDATED

SUPERSEDED

禁止只写模糊的：

“测试成功”

必须明确：

成功到什么程度。

---

## 11. 信息可信度优先级

发生冲突时，按以下优先级判断：

1. 最新真实机器人运行报告
2. 最新实际源程序
3. CURRENT_STATUS.md
4. VERIFIED_TESTS.md
5. GDK 4.1.5 官方技术资料
6. PROJECT_CONTEXT.md
7. Archive 中旧 MD
8. Copilot 历史聊天

Copilot 历史聊天属于：

历史资料。

不是最终 Source of Truth。

---

## 12. 新程序开发前强制读取

开始新的程序开发前，应优先读取：

1. PROJECT_CONTEXT.md
2. CURRENT_STATUS.md
3. VERIFIED_TESTS.md
4. CURRENT_STATUS 中指定的 Current Program
5. 当前程序对应的最新 Report
6. 涉及 GDK 接口时再读取 GDK_SDK_4.1.5.md

避免：

直接根据历史聊天重新推断开发状态。

---

## 13. 程序版本规则

避免：

xxx_v1.py
xxx_v2.py
xxx_v3.py
xxx_v4.py
xxx_v5.py

无限增加。

如果一组测试属于同一验证目标：

优先使用一个程序覆盖一组相关验证。

只有在：

- 安全逻辑发生重大变化
- 控制架构变化
- 接口协议变化
- 原版本必须保留作为验证证据

时才增加主要版本。

---

## 14. 程序发布规则

程序开发完成后必须：

1. 保存到正确项目目录
2. 确认目标文件真实存在
3. 不能只生成临时附件
4. 完成必要的语法检查
5. 完成必要的静态安全检查
6. 明确告诉用户运行哪个文件
7. 明确说明程序是否会运动机器人
8. 明确说明程序不会做什么
9. 同时生成测试方法

---

## 15. 测试方法规则

程序完成后必须一并给出具体测试方法。

至少包括：

1. 运行方式
2. 启动后应该看到什么
3. 用户输入顺序
4. 每一步真机观察点
5. 正常继续条件
6. 立即停止条件
7. 程序最终生成什么报告
8. 应将哪些结果提供给 Copilot

---

## 16. 项目边界：最高优先级

本项目与以下项目完全独立：

dual_arm_grasping_blue_basin

该项目对应另一条独立开发主线：

“双臂料盆视觉定位开发”

虽然两个项目都会出现：

- G2
- YOLO
- O10
- ROS 2
- GDK 4.1.5
- Depth
- TF
- PreGrasp

但它们不是同一个项目。

---

## 17. 禁止从料盆项目自动继承的信息

除非用户明确要求复用，否则禁止把下列内容写成本项目事实：

- dual_arm 路径
- dual_arm_grasping_blue_basin 路径
- 蓝色料盆几何尺寸
- TrayPose
- Tray Pick Zone
- 料盆 Stable Gate
- 料盆 YOLO 模型
- 料盆视觉定位结果
- 料盆 Depth 参数
- 料盆 TF / 标定结果
- 料盆 PreGrasp
- 双臂抓盆策略
- 左右 O10 同步抓盆
- 找盆前头部 23.99°
- 110～121 系列的料盆项目验证结果
- 200～204 系列的料盆视觉程序状态

这些都属于另一开发主线。

---

## 18. 允许跨项目复用的内容

允许复用技术方法，例如：

- GDK 4.1.5 API 使用经验
- O10 Joint Name 处理方法
- 安全 Gate 设计
- Report 结构
- Read Only Probe 设计
- Dry Run 方法
- 状态读取方法
- YOLO + Depth + TF 通用架构

但是：

技术方法可以迁移。

验证结论不能迁移。

从另一个项目复制的程序或参数进入本项目后：

必须重新验证。

---

## 19. 新聊天恢复规则

以后不依赖一个无限增长的 Copilot 长聊天保存项目状态。

新聊天启动时优先读取：

PROJECT_CONTEXT.md
→ CURRENT_STATUS.md
→ VERIFIED_TESTS.md
→ Current Program
→ 最新 Report

必要时：

→ GDK_SDK_4.1.5.md

不需要重新读取几十万字历史聊天。

历史 TXT 只作为：

Archive / 追溯资料。

---

## 20. 本项目长期方向

当前阶段即使正在做：

O10 打开
O10 握拳
O10 单关节测试
O10 Terminal Demo
O10 Large Arc Characterization

也必须记住：

这些都是迁移过程中的验证任务。

最终必须回到：

YOLO 产品识别
→ 产品稳定
→ 三维定位
→ G2 右臂 PreGrasp
→ O10 Prepare
→ Approach
→ O10 Grasp
→ Lift
→ Transfer
→ Release

这才是本项目主线。