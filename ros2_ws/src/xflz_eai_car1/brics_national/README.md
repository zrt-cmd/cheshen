# BRICS 国赛（brics_national）· 智慧工厂物资分拣配送

> 基于 RK3576 + ROS 2 Humble 的端到端自主分拣系统（国赛版，独立于选拔赛 BRICS-FS-57）。
> 流程：**语音直触发 → 过窄道(0.45m) → 沿边探索搜索 → 逐件抓取投放(×3) → 返航停车**。

## 文档导航

| 文档 | 内容 |
|---|---|
| [docs/00_需求规格.md](docs/00_需求规格.md) | 需求总纲：阶段流程 / 场地布局 / FR 功能清单 |
| [docs/01_技术方案.md](docs/01_技术方案.md) | 架构 + 技术方案（探索搜索/抓取/投放/OCR） |
| [docs/02_接口与消息定义.md](docs/02_接口与消息定义.md) | 模块接口 + 消息定义（含视觉检测链路 §1.5） |
| [docs/03_测试验证.md](docs/03_测试验证.md) | 验收标准 + M0~M7 模块化验证步骤 |
| [TODO.md](TODO.md) | 开发进度（唯一进度真相） |

## 场地与关键参数

| 项 | 值 |
|---|---|
| 物品领取区 | **1.8 × 1.35 m**，3 件物品距墙体 0.3m 内任意（靠墙） |
| 仓库区 | **4.5 × 1.8 m**，仓库牌 OCR 识别（食品/日用品/电子） |
| 通道 | 仓库区与物品搬运区间 **0.45m 宽**通道 |
| 物品 | 3 大类（食品/日用品/电子）× 6 = 18 种，普通 YOLO(无角度)识别 bbox，深度反投影算位 |
| 探索 | 沿矩形**四边闭环**走一圈 + 边走边实时 YOLO（限速 ≤0.1 m/s） |
| 投放 | **拿一件投一件**：抓→进仓前 OCR 识别仓→导航 waypoint A/B/C→投放 |
| 图 | **需先建图**（M0 前置）：两区 + 通道 + waypoint |

## 包结构（`car1_national*`，独立于 brics 自持逻辑）

| 包 | 模块 | 状态 |
|---|---|---|
| `car1_national_msgs` | 消息/服务：`CubeDetect`/`OcrInfer` + `CubeDetection`/`OcrLine`/`OcrResult` | ✅ 已建 |
| `car1_national_speech` | M1 语音直触发（3 唤醒词任一） | ✅ 已建 |
| `car1_national_channel` | M2 过窄道（7 步 FSM + 雷达墙线驱动 + EKF 转 90°）<br>M2b 墙距刹车+开口判定+90°转向循环（`wall_brake_node`，真机 7/7 ✅） | ✅ 已建 |
| `car1_national_perception` | M3 视觉 YOLO + 深度定位（DetectSkill/DepthLocator） | ✅ 已建 |
| `car1_national_explore` | M3b 探索搜索（四边闭环 + 边走边检 + 检出暂停续搜） | ✅ 已建 |
| `car1_national_grasp` | M3c 抓取（base 位 → IK，够不到径向逼近再 IK） | ✅ 已建 |
| `car1_national_place` | M4 投放（TTS 播报 + 进仓前 OCR + waypoint A/B/C） | ✅ 已建 |

> OCR 感知复用 brics C++ `ocr_node`（`/ocr_node/ocr`）；国赛只持 Python 逻辑层。

## 数据流（自主任务链路）

```
语音唤醒 → /mission_orchestrator/start → 过窄道(0.45m)
  → 探索(沿边闭环走 + 边走边 YOLO) ─检出 base位→
  → 抓取(IK/径向逼近) 订阅 /explore/detected
  → 投放(TTS播报 + 进仓前OCR确认 + 导航 A/B/C) 订阅 /grasp/result
  → 返航停车 → 任务结束
```

## 复用（brics 已验证能力，按需拷贝进国赛，勿跨包直调）

| 能力 | brics 源 |
|---|---|
| 机械臂 IK/抓取 | `arm_skill.py` + `_kin.py`（引共享 `arm/kinematics`） |
| 仓库 OCR | `warehouse_skill.py`（`/ocr_node/ocr`） |
| 导航 | `nav_skill.py` |
| TTS | `tts_skill.py` |
| 分类 | `cube_skill.py` CubeClassifySkill |
| waypoint/labels | `waypoints.yaml` / `warehouse_labels.yaml` / `cube_labels.yaml`（占位，现场标定） |

## Build

```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws
colcon build --packages-select car1_national_msgs car1_national_perception \
  car1_national_explore car1_national_grasp car1_national_place --symlink-install
source install/setup.bash
```

## 待做（详见 TODO.md）
- M0 建图（前置）+ waypoint 标定
- M1~M4 真机验证 / 标定（f_px/base_cam_offset/墙线符号/grasp_offset）
- M5 白框对齐（frame_align）、M6 返航停车、M7 任务编排 + 全流程联调