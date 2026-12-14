# BRICS 国赛（brics_national）· 开发待办

> **目标**：完成国赛「语音直触发 → 过窄道(0.45m) → 沿边探索搜索+逐件抓取投放(×3) → 返航停车」全流程自主任务。
> **依据**：`docs/00_需求规格.md`（需求）、`docs/01_技术方案.md`（方案）、`docs/03_测试验证.md`（验收）。
> **说明**：模块化开发——每功能独立验证（M0~M6），通过后再由状态机编排串联（M7）。方案进 `docs/`，进度进本文件。
> **状态标记**：⬜ 未开始 / 🟡 进行中 / ✅ 已通过（verify 闭环）/ ❌ 失败

---

## 场地与关键参数（国赛，用户确认 2026-09-08）

| 项 | 值 |
|----|----|
| 物品领取区 | **1.8 × 1.35 m**，3 件物品**距墙体 0.3m 内任意位置**（靠墙摆放） |
| 仓库区 | **4.5 × 1.8 m**，仓库牌 OCR 识别 |
| 通道 | 仓库区与物品搬运区之间 **0.45m 宽**通道 |
| 物品 | 3 大类（食品/日用品/电子）× 6 = 18 种，每类各 1 共 3 件 |
| 探索策略 | **预设扫描路径沿边** + 边走边实时 YOLO（不需覆盖全区域）；**底盘限速 ≤0.1 m/s** |
| 探索路径 | **沿矩形四边闭环走一圈**（见下方 ASCII 图）——领区为矩形 1.8m(长)×1.35m(宽)，物品可贴任一面墙（含短边），故必须走完整圈覆盖全部 4 面墙 |

```
探索路径（绕 1.8×1.35 矩形外沿一圈，车头朝墙/朝内，相机盖墙边 0.3m 带）:
        —— 北墙 1.8m ——▶
        │               │
   西墙 │               │ 东墙
     ▲  │               │  ▼
        │               │
        —— 南墙 1.8m ◀——
   （1.35m 宽；箭头为行进方向）
走 4 段: 北墙(1.8m)→东墙(1.35m)→南墙(1.8m)→西墙(1.35m)，回到起点；一圈未完找齐→反向再绕一圈
```

| 抓取/探索姿态 | **同一姿态**（探到后不在臂可达范围 → 视觉挪车收敛，复用 brics） |
| 投放时机 | **抓一件投一件**：抓→进仓 OCR 识别→投放→回探索续搜 |
| 建图 | **前置**：两区+通道建图 + waypoint |

---

## 待办清单（按执行顺序 M0→M7）

### 前置 · 建图（M0）
- [ ] 建两区 + 0.45m 通道地图（`car1_slam` slam_toolbox + lidar）→ 存 `maps/`
- [ ] 标 waypoint：`parking` / 领区搜索路径 / `warehouse_A/B/C` / 通道出入口
- [ ] 验证：地图覆盖领取区+仓库区+通道，AMCL 基于定位初始化成功

### M1 · 语音直触发（已建 `car1_national_speech`）
- [x] 三唤醒词任一命中 → 调 `/mission_orchestrator/start`（删 ASR/LLM）✅
- [ ] 真机验证：说三词任一 → 触发一次；无关词不触发（`03_测试验证.md` M1）

### M2 · 过窄道（已建 `car1_national_channel`）
- [x] 7 步 FSM + 雷达墙线驱动 + EKF 转90° + 穿前臂收起 ✅
- [ ] 真机验证：`/channel_nav/completed=true` + 出口误差 <0.15m（`03` M2）；标定墙线符号
- [ ] **控制环演进（先测 P 再集成 PID，见 `01_技术方案.md §4.2.1`）**
  - [ ] 先真机测**无 PID（当前纯 P）**：是否顶前墙 / 微斜 / 贴墙固定偏差
  - [ ] 若需要 → 加三环：纵向 vx 前墙软减速(P)、横向 vy P+小I、航向 wz P+小I（限幅抗饱和）；补 `vx_band/ki_yaw/ki_lat/i_limit` 参数（`config/channel.yaml`）

### M2b · 墙距刹车 + 开口判定 + 90° 转向循环（`wall_brake_node.py`，✅ 真机通过）
- [x] 纯雷达：前墙软停（推 P）→ 停稳 → **小幅修航向**（≤8°/0.25rad·s⁻¹）→ 判左右开口 → **EKF 闭环转 90°** → 循环 ✅
- [x] **停止条件只由开口决定**：两侧都开口 = 到达目的地（直行中即停）；两侧都是墙 = 死胡同；前方无墙 → 继续直行找墙 ✅
- [x] 自适应居中（`left+right` 判据，与车横向位置无关）；`fixed` 贴指定侧墙可切换 ✅
- [x] 抗污染/抗噪声：前墙角点剔除（`|y|` 主峰）、**假墙拒识**（线角>40°+残差护栏）、航向 EMA 低通+死区 ✅
- [x] 离线测试 `test_wall_brake_offline.py` 全通过 ✅
- [x] **真机 7 圈全通过**（2026-09-10）：停距误差 ≤9mm、方正角 ≤1.2°、转向误差 0.7~2.1°；第 7 圈由"两侧都开口"正确终止 ✅
- [ ] 转向参数（`turn_tol_deg`/`turn_wz_max`）接入命令行，便于现场调
- [ ] 负距离显式校验（异常值双保险）
- [ ] `wb_autorun.py`（自动后退+触发+记录）从 `/tmp` 挪进 `verification/`

### M3 · 视觉 YOLO 检测 + 深度定位（已建 `car1_national_perception` / `car1_national_msgs`）
- [x] 国赛消息包 `car1_national_msgs`：`CubeDetect.srv` + `CubeDetection.msg` + `OcrInfer.srv`/`OcrLine.msg`/`OcrResult.msg`（独立于 brics、逐字段一致）✅
- [x] 检测节点 `cube_detector`：`item_detect.rknn` 18 类普通 YOLO（无角度）→ `/cube_detector/detect` ✅
- [x] 深度定位器 `DepthLocator.get_pose(bbox)`：中心深度反投影 + TF → base_link (x,y,z) ✅
- [x] 检出 skill `CubeDetectSkill.detect()`：YOLO + 深度定位一步到位，置信度护栏 + 取最靠上 ✅
- [ ] 真机验证：识别物品 bbox + 算 base 位（位置误差 <0.05m）；离线 mock 深度/相机校验反投影
- [ ] 待现场标定：`f_px` / `base_x_cam` / `base_z_cam`（参考 brics verify_cube_locate）

### M3b · 探索搜索（`car1_national_explore`）
- [x] `ExploreSkill`：矩形四边闭环走一圈 + 边走边 YOLO + 检出暂停续搜 ✅
- [x] 离线 FSM 测试 `test_explore_offline.py` 通过（检出→暂停→续搜→四边→REVERSE→FINISHED；去重）✅
- [x] 行驶限速 ≤0.1m/s（`config/explore.yaml` `vx_max`）；检出即暂停 + 发 `/explore/detected`(base 位) ✅
- [ ] 真机验证：四边闭环走完不触墙、检出≥3 件（`03` M3b）

### M3c · 抓取（`car1_national_grasp`）
- [x] `ArmSkill`+`_kin` 拷贝 brics（IK/夹爪/到位/姿态）✅
- [x] `GraspSkill`：base 位 → IK 抓取；够不到径向逼近(0.05m)重定位再 IK；空抓重做 ≤2；耗尽→失败 ✅
- [x] 订阅 `/explore/detected` 触发；`/grasp/status`、`/grasp/result` ✅
- [x] 离线测试 `test_grasp_offline.py` 通过（可达直达/不可达近抓/永不可达失败）✅
- [ ] 真机验证：固定位抓取 10 次成功率 ≥80%

### M4 · 投放（`car1_national_place`）
- [x] `TtsSkill`/`WarehouseSkill`/`NavSkill`/`CubeClassifySkill`/`ArmSkill` 拷贝 brics（进仓前 OCR 走 `/ocr_node/ocr`）✅
- [x] `PlaceSkill`：分类→TTS 播报→查目标仓→巡 A/B/C（导航+进仓前 OCR 识别验证）→drop 投放→TTS 确认 ✅
- [x] `place_node` 订阅 `/grasp/result` 触发；waypoint 参考 brics 占位 ✅
- [x] 离线测试 `test_place_offline.py` 通过（分类→播报→查目标仓→巡查 A/B→OCR 命中→投放）✅
- [ ] 真机验证：进仓前 OCR 正确率 100%（离线）+ 单帧 OCR <200ms；3 仓巡查命中投放
- [ ] 现场建图后重标 `waypoints.yaml`（仓库 A/B/C + parking）

### M5 · 精准投放（frame_align 白框对齐，待做）
- [ ] 接入 brics `frame_align_skill`（白框对齐挪车闭环）
- [ ] 验证：10 次不压线率 ≥90%、偏差 <30mm、仓库正确（`03` M5）

### M6 · 返航停车（待做）
- [ ] 3 件投完后导航回 parking + TTS「任务结束」
- [ ] 验证：停车误差 <0.15m（`03` M6）

### M7 · 任务编排 + 全流程联调（待做）
- [ ] 状态机 orchestrator 串 M0~M7：唤醒→窄道→3×(探索搜→抓→进仓OCR→投)→返航
- [ ] 完整跑通 + 无人工干预 + 不触碰设施（`03` M7）

### 待做（汇总）
- [ ] **建图（M0，前置）**：两区 + 0.45m 通道、标 waypoint、AMCL 初始化
- [ ] **真机联调**：M1~M4 各模块真机验证 + M7 全流程
- [ ] **M5 白框对齐** / **M6 返航**，(见上)

---

## 复用（从 brics 拉取，勿重构）

| 能力 | brics 源 | 国赛用途 |
|----|----|----|
| 状态机引擎 | `brics/.../state_machine.py` | 自建编排层复用其引擎思路 |
| 机械臂 IK/夹爪/姿态 | `skills/arm_skill.py` | 抓取/投放姿态 |
| 找方块/分类/挪车 | `skills/cube_skill.py` | 探索抓取 LOCATE/CLASSIFY/挪车 |
| 线框对齐 | `skills/frame_align_skill.py` | 投放对齐（需接） |
| 仓库 OCR | `skills/warehouse_skill.py` `_ocr`/`match_label` | 进仓前识别 |
| 导航 | `skills/nav_skill.py` | goto/return |
| TTS | `skills/tts_skill.py` | 播报 |
| 过窄道 | `car1_national_channel`(已验证) | 0.45m 段 |
| 语音 | `car1_national_speech`(已验证) | 启动 |

## 已实现能力（包状态）
- `car1_national_speech`：M1 ✅（wake_trigger_node）
- `car1_national_channel`：M2 ✅（channel_nav_node 7 步 FSM）

## 验证脚本位置
- 国赛新增 `verification/`（M2 窄道、M3 探索、M4 仓库 OCR）只做「评测 + 标定」，工程能力进 `car1_national*` 包。