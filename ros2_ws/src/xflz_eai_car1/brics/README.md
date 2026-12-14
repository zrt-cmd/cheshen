# BRICS-FS-57 模块三：智慧工厂物资分拣配送

> 基于 RK3576 + ROS 2 Humble 的端到端自主分拣系统。
> 比赛：2026 金砖国家职业技能大赛 · 人工智能多模态与电子设计技术（选拔赛）。

## 文档导航

| 文档 | 内容 |
|---|---|
| [docs/01_技术方案.md](docs/01_技术方案.md) | 架构设计 + 技术方案（识别/定位/旋转抓取/投放） |
| [docs/02_接口与消息定义.md](docs/02_接口与消息定义.md) | 模块逻辑 + 接口 + 消息定义（待补） |
| [docs/03_测试验证.md](docs/03_测试验证.md) | 验收标准 + 测试步骤（待补） |
| [TODO.md](TODO.md) | 进度追踪（唯一进度真相） |
| [competition/技术规程_...md](competition/技术规程_BRICS-FS-57_选拔赛_技术参考.md) | 比赛规则原文（权威依据） |

## 评分结构（100 分）

| 评分项 | 分值 | 实现 |
|---|---|---|
| 识别+播报 | 12（3×4） | YOLO-OBB 18 类 + TTS |
| 夹取搬运 | 24（3×8） | YOLO 找方块 + 深度定位 + IK(yaw) |
| 精准投放 | 36（3×12） | OCR + frame_align + 深度反投影 |
| 返航停车 | 12 | Nav2 + ≥3 轮进框 |
| 安全运行 | 16 | costmap 通胀 + 限速 |

**关键得分点**：精准投放（36）> 夹取搬运（24）> 安全（16）> 识别（12）= 返航（12）。

## 代码结构

```
brics/
├── car1_brics_msgs/         # 自定义消息/服务（OcrInfer、VlmInfer、WarehouseMap…）
├── car1_rknn_perception/    # RKNN 感知：OCR 节点 + VLM 节点（C++）
├── car1_yolo_perception/    # YOLO 检测：cube_detector（找方块）+ item_obb（物品分类+旋转）
├── car1_brics_task/         # 任务编排：13 态状态机 mission_orchestrator
├── competition/             # 比赛规则 + 识别板素材（18 类）
├── maps/                    # SLAM 场地地图
├── verification/            # 前置验证脚本（.py/.yaml/.sh，保留工具）
├── tools/                   # 地图/bag 分析工具
└── docs/                    # 技术方案 / 接口消息 / 测试验证
```

## 快速开始

```bash
source /opt/ros/humble/setup.bash
cd /home/iflytek/ros2_ws

# 构建 BRICS 包
colcon build --packages-select \
  car1_brics_msgs car1_rknn_perception car1_brics_task --symlink-install
source install/setup.bash

# 一键启动（bringup + arm + camera + navigation + OCR/VLM + speech + task，错峰启动）
ros2 launch car1_brics_task brics_mission.launch.py

# 触发任务（双触发）
ros2 service call /mission_orchestrator/start std_srvs/srv/Trigger
# 或说唤醒词「小飞小飞，快速出发执行任务」自动启动
```

**空转验证**（不开硬件，全模拟跑状态机）：
```bash
ros2 launch car1_brics_task brics_mission.launch.py \
  start_navigation:=false start_arm:=false start_camera:=false \
  start_perception:=false start_speech:=false \
  auto_start:=true dry_run:=true nav_simulate:=true \
  ocr_simulate:=true cube_simulate:=true
```

**任务状态话题**：`/car1_brics_task/status`(String)、`/car1_brics_task/state`(MissionState)、`/brics/warehouse_map`(WarehouseMap)。
