# G2_PROJECT_INDEX.md
# G2 开发项目总索引

> 本文件只用于识别 G2_Project 下不同开发项目的身份和边界。
> 不记录详细开发状态。
> 每个项目的实际状态必须读取对应项目自己的 CURRENT_STATUS.md。

---

# 项目 A
## G2 产品 YOLO 视觉抓取 - O10 灵巧手迁移

项目 ID：

g2_product_vision_grasp_o10

Windows 根目录：

G2_Project\inverse_kinematicas-basice-grasping

完整路径：

C:\Users\lzhang295\OneDrive - kochind.com\OpEx\创新中心\具身智能\G2_Project\inverse_kinematicas-basice-grasping

来源：

“智元 G2 机器人Yolo视觉抓取开发”

后续主要聊天：

“优化文件访问与开发效率”

项目目标：

把原来的：

G2 + YOLO + OmniPicker / 夹爪产品抓取

升级为：

G2 + YOLO + 右 OmniHand O10 灵巧手产品抓取。

主要程序族：

47～90：
原产品视觉抓取系统

90：
GDK 4.1.5 迁移 / 产品抓取高层基线

91：
右 O10 灵巧手迁移 / 表征

主要硬件：

- G2
- 右机械臂
- 右 OmniHand O10

启动上下文：

PROJECT_CONTEXT.md
CURRENT_STATUS.md
VERIFIED_TESTS.md

---

# 项目 B
## 双臂料盆视觉定位与抓取

项目 ID：

dual_arm_grasping_blue_basin

Windows 根目录：

G2_Project\dual_arm_grasping_blue_basin

项目来源：

“双臂料盆视觉定位开发”

项目目标：

针对蓝色塑料料盆：

视觉识别
→ Depth
→ TrayPose
→ 稳定性判断
→ 双臂 PreGrasp
→ 左右 O10 协同抓取。

主要程序族包括：

110～121：
该项目的 O10 / 双臂相关验证

200～204：
该项目的料盆视觉开发

主要硬件：

- G2
- 左机械臂
- 右机械臂
- 左 O10
- 右 O10

该项目有自己独立的：

PROJECT_CONTEXT.md
CURRENT_STATUS.md
VERIFIED_TESTS.md

---

# 最高优先级项目识别规则

判断一个程序 / Report / 参数属于哪个项目时：

第一判断条件：

文件实际所在项目根目录。

第二判断条件：

PROJECT_CONTEXT.md 中的 project_id。

第三判断条件：

程序任务目标。

第四判断条件：

程序编号。

不能只根据以下关键词判断：

G2
YOLO
O10
Depth
TF
GDK
PreGrasp

因为两个项目都可能使用这些技术。

---

# 两个项目禁止互相继承的内容

禁止自动互相继承：

- Current Program
- Current Status
- VERIFIED_TESTS
- PreGrasp 坐标
- Joint Target
- Safety Threshold
- TF 标定结果
- Camera 参数
- 产品 / 料盆 Geometry
- Stable Gate 参数
- 当前 Blocker
- 测试 Pass / Fail

---

# 可以跨项目复用的内容

允许复用：

- GDK 4.1.5 已确认 API 使用方法
- O10 通用状态读取方法
- Joint Name Normalization 方法
- Report 设计
- Dry Run 方法
- Safety Gate 编程思想
- PyCharm 运行方式
- ROS 2 Humble 基础环境
- /usr/bin/python3.10 开发基线

但是：

代码可以借鉴。

测试结论不能继承。

参数可以参考。

不能未经本项目重新验证就成为正式参数。

---

# 项目切换规则

当用户说：

“回到开发主线”

不能自动决定是哪一个主线。

必须先根据：

当前项目路径
+ 当前程序
+ CURRENT_STATUS.md

确定项目身份。

如果仍然存在歧义：

询问用户。

不能通过最近一次聊天内容自行猜测。

---

# 新 Copilot 聊天启动原则

不要把几十万字聊天重新复制给新的聊天。

正确方式：

先确定 project_id

然后进入对应目录读取：

PROJECT_CONTEXT.md
CURRENT_STATUS.md
VERIFIED_TESTS.md

然后读取：

Current Program
最新 Report

这样恢复开发上下文。

---

# GDK 共享技术资料

两个项目共同允许参考：

G2_Project\GDK_SDK_4.1.5.md

它属于：

共享 SDK 技术参考。

它不属于任何一个具体项目的 CURRENT_STATUS。

---

# 最终原则

项目目录决定身份。

PROJECT_CONTEXT 决定边界。

CURRENT_STATUS 决定当前开发位置。

VERIFIED_TESTS 决定什么已经真正验证。

源码决定程序当前实际实现。

Report 决定实际运行发生了什么。

历史 Copilot 聊天只负责追溯。

绝不能再用一个超长聊天同时承担以上所有职责。