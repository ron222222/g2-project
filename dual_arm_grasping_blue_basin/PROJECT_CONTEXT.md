# PROJECT_CONTEXT.md
# 智元 G2 双臂蓝色料盆视觉定位与灵巧手抓取项目

> 本文件记录项目长期稳定的目标、边界、环境和开发原则。
> 本文件不记录每日进度。
> 当前开发位置以 CURRENT_STATUS.md 为准。
> 真机验证结果以 VERIFIED_TESTS.md 为准。

---

## 1. 项目身份

项目 ID：

dual_arm_grasping_blue_basin

项目名称：

智元 G2 双臂蓝色料盆视觉定位与 OmniHand O10 协同抓取

Windows 项目根目录：

C:\Users\lzhang295\OneDrive - kochind.com\OpEx\创新中心\具身智能\G2_Project\dual_arm_grasping_blue_basin

主要开发环境：

- Ubuntu
- ROS 2 Humble
- Python：/usr/bin/python3.10
- agibot_gdk：4.1.5
- IDE：PyCharm
- 机器人：智元 G2
- 末端执行器：左 OmniHand O10 + 右 OmniHand O10
- 视觉：YOLO + Depth + TF

GDK 技术依据：

C:\Users\lzhang295\OneDrive - kochind.com\OpEx\创新中心\具身智能\G2_Project\GDK_SDK_4.1.5.md

---

## 2. 项目目标

本项目的长期目标是：

使用 G2 左右机械臂和左右 OmniHand O10，对蓝色塑料料盆进行视觉识别、三维定位、双臂接近、双手抓取、抬升、搬运和释放。

目标流程：

固定 Pick Zone
→ 机器人头部进入视觉观察姿态
→ YOLO 检测料盆
→ Depth 计算三维位置
→ Camera 坐标转换到 base_link
→ Stable Gate 判断料盆位置稳定
→ 输出 TrayPose
→ 计算左右双臂 PreGrasp
→ 左右 O10 进入抓取准备姿态
→ 双臂接近料盆
→ 拇指进入盆内
→ 四指位于盆沿外侧并托住翻边
→ 双手建立稳定抓取
→ 双臂同步抬升
→ 搬运
→ 放置并释放

---

## 3. 抓取对象

当前主要对象：

蓝色塑料料盆。

已知几何信息：

- 上口外形约：440 × 320 mm
- 底部约：377 × 263 mm
- 高度约：100 mm
- 盆沿内宽约：12 mm
- 盆沿厚度约：1 mm
- 向下翻边高度约：8 mm
- 圆角半径约：50 mm

以上数据用于早期抓取策略、PreGrasp 和手指接触方式设计。

最终正式参数必须结合：

- 实物测量
- 相机结果
- 左右 O10 实际尺寸
- G2 双臂可达性
- 真机测试

重新确认。

---

## 4. 抓取策略

当前主要抓取概念：

- 左右 O10 分别抓住料盆左右两侧盆沿；
- 拇指从盆沿上方或内侧进入盆内；
- 四指位于盆沿外侧；
- 四指应能够托住盆沿向下翻边；
- 双手对称或近似对称抓取；
- 双臂同步抬升，降低料盆旋转和滑落风险。

该策略目前属于：

工程目标和待逐步验证的抓取方案。

不能因为手指可以单独运动，就认为完整料盆抓取已验证。

---

## 5. 视觉策略

本项目采用固定 Pick Zone 思路。

人员或上游设备将料盆放置在大致固定区域。

视觉系统负责：

- YOLO 检测 tray；
- Depth 获取距离和三维位置；
- 根据相机内参计算 Camera XYZ；
- 使用 TF 或经过验证的坐标转换得到 base_link 坐标；
- 判断检测位置是否稳定；
- 输出可供双臂规划使用的 TrayPose。

本项目不以视觉引导底盘精确对位作为当前首要目标。

主要采用：

固定区域放置 + 双臂小范围位置补偿。

---

## 6. 视觉输出边界

视觉工作流应输出：

TrayPose

建议至少包括：

- 时间戳
- 相机 Frame
- Base Frame
- 料盆中心位置 X/Y/Z
- 料盆 Yaw 或主方向
- 检测置信度
- Depth 有效性
- Stable 状态
- 数据质量状态
- 坐标转换状态

视觉工作流本身默认不应直接控制：

- 机械臂运动
- O10 运动
- 底盘运动

视觉应先提供：

经过质量检查的 TrayPose。

运动程序再决定是否使用。

---

## 7. 视觉执行前头部姿态

执行找盆或料盆视觉定位前：

机器人头部需要先调整到 23.99°。

该角度属于本项目的视觉观察前置条件。

它不属于另一个产品抓取项目。

在没有新标定证据前，不应随意修改。

---

## 8. 项目内部两条工作流

本项目内部包含两个相互协作、但需要分开验证的工作流。

### 工作流 A：O10 与双臂控制

主要内容：

- 左右 O10 状态读取
- O10 Joint Contract
- 单关节动作表征
- 多关节动作表征
- Open / Close / PreGrasp
- 左右机械臂状态读取
- 单臂 PreGrasp
- 双臂同步 PreGrasp
- 双臂接近
- 双手抓取
- 双臂同步抬升

程序编号主要包括：

110～121 系列及后续双臂程序。

### 工作流 B：料盆视觉定位

主要内容：

- 200：数据采集
- 201：YOLO 检测
- 202：Depth XYZ
- 203：Camera → Base
- 204：Stable Gate

视觉工作流只在自身输出可靠后，才能与双臂工作流集成。

---

## 9. 当前推荐目录结构

```text
dual_arm_grasping_blue_basin
│
├─ PROJECT_CONTEXT.md
├─ CURRENT_STATUS.md
├─ VERIFIED_TESTS.md
├─ DECISIONS.md
│
├─ docs
│  ├─ status
│  │  ├─ CURRENT_STATUS_BASIN_DUAL_ARM_O10.md
│  │  └─ CURRENT_STATUS_BASIN_TRAY_VISION.md
│  └─ archive
│     └─ chat_history
│
├─ src
│  ├─ O10_hand
│  ├─ dual_arm
│  └─ vision
│
├─ artifacts
├─ reports
└─ models