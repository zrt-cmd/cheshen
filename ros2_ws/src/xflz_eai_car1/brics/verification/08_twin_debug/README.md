# 08_twin_debug —— 视觉动态抓取孪生校验调试台

**本工具专门用于「视觉动态抓取」的孪生校验**：把抓取链路（深度相机 → TF → IK → 抓取）的每个中间结果可视化到浏览器 3D 孪生上，回答「坐标对不对 / TF 对不对 / TCP 对不对 / IK 偏差多少 / 能否抓到」这几类问题。

**核心价值**：先看后动——算出的抓取姿态先在孪生上模拟确认，再下发真机执行，避免真机盲动抓错。

---

## 1. 原理

```
真机数据(已有)                 twin_bridge_node.py                   浏览器孪生
/tf /joint_states   ──订阅──┐  ├─ FK → 实际TCP      socket.io emit    ├─ 关节/底盘同步
/arm_controller/            │  ├─ 关键TF坐标系      ┌─ 相机画面+检测点
  target_pose      ──订阅──┤  ├─ RGB/depth→JPEG    │  ├─ 点读(点击画面读3D)
/ascamera_hp60c/   ──订阅──┘  └─ ik_request→IK     │  ├─ 目标/实际TCP 对比
                              └─ query_point→点读   └─ 孪生模拟+下发执行
```

- **同步**：真机关节角/位姿实时驱动孪生模型（`setJointValue` + 底盘 pose）
- **控制**：浏览器设定目标 TCP → 真机 IK → 孪生模拟关节 → 确认后下发真机执行
- **计算全在真机 Python**：FK/IK 用 `car1_kinematics`，点读/反投影用真机内参 + TF。前端不做运动学计算
- 非物理仿真：抓取判定用几何近似（夹爪开口 vs 方块尺寸）

## 2. 一键启动

```bash
cd ~/ros2_ws/src/xflz_eai_car1/brics/verification/08_twin_debug
./run_twin_debug.sh              # 一键：智能检测并拉起 bringup + 相机 + arm_controller + 调试台
```

`run_twin_debug.sh` 自动检测：
- `/joint_states` 未在 → 自动带 **bringup**（base_driver + TF + EKF + servo controller）
- 相机话题未在 → 自动带**相机驱动**（ascamera）
- 已在 → 跳过对应驱动，避免重复抢串口

可选参数：
```bash
./run_twin_debug.sh --minimal        # 只起调试台（前置你已手动起好）
./run_twin_debug.sh --no-camera      # 不起相机、调试台不订阅相机
./run_twin_debug.sh --detect         # 启用方块检测
./run_twin_debug.sh --port=8002      # 改端口
```

浏览器访问：板子上 `chromium http://localhost:8001/`；其他机器 `http://<板子IP>:8001/`

> **机械臂姿态**：默认跳过 init_pose 归位（`run_init_pose:=false`），机械臂保持不动，方便预设测试姿态。

> **重要**：调试台会自动启动 `arm_controller`（订阅 `/arm_controller/joint_command`）。若没有它，"下发真机执行"会显示"已下发"但**不执行**。

## 3. 页面元素

- 顶栏：**孪生跟随:开**（真机关节覆盖滑杆）、状态徽章（●已连接/○断开）
- **模型上的实时坐标系**（连上孪生后自动显示，红/绿/蓝三轴）：
  - `tcp_actual` = `tcp_link` 实时位姿（Python FK 每帧算）
  - `camera` = `camera_depth_optical_frame` 实时位姿（深度相机光学中心）
- **孪生 tab**（右侧面板）：
  - 相机画面（真机 RGB + 深度），**点击 RGB 画面读取该点深度与 base 系坐标**
  - 真机 IK：输入 x/y/z/pitch → 求解
  - TCP 对比：目标 vs IK 后 vs 实际（打印位移误差）
  - 下发执行：把 IK 关节角发真机，显示关节 cmd vs actual 偏差
- Link Axes / Axes：原查看器的静态坐标系

## 4. 视觉动态抓取孪生校验——调试教程

### 4.1 校准链路（推荐按顺序）

抓取链路各环节的校验方法，**从源头到末端**：

| 环节 | 怎么校验 | 界面怎么看 |
|---|---|---|
| **① 深度测距** | 点击地面 → 看 base z 应≈0 | 若 z 偏高（0.04-0.09），深度可能偏小（实测该相机偏小 ~26%），需深度补偿 |
| **② 相机内参** | 点击画面不同位置，深度/坐标应连续 | 内参用 `rgb0/camera_info` 真值（fx=594.5, cx=350.3, cy=237.5），勿用硬编码 |
| **③ TF 外参** | 看模型上 `camera` 坐标系位置/朝向 | 应贴合相机 mesh；`camera_depth_optical_joint` 有 `y=0.0165` 标定偏移 |
| **④ 检测中心** | `--detect` 后看 2D 检测框 + 3D marker | 2D 中心对准方块中心，3D marker 落位 |
| **⑤ 目标→IK** | 孪生 tab 输入目标 → 求解 | 看 IK 关节角 + IK 后 TCP（应≈目标） |
| **⑥ 实际执行** | 下发执行 → 看 cmd vs actual 偏差 | 偏差小=舵机到位；大=未执行或执行误差 |

### 4.2 核心操作流程（视觉动态抓取校验）

1. **启动** `./run_twin_debug.sh`，浏览器打开
2. **确认孪生同步**：动真机机械臂，模型跟随；状态徽章变绿
3. **确认坐标系**：`tcp_actual` 在末端、`camera` 在相机位置
4. **点击相机画面**：点地面（看 z 应≈0）、点目标方块（看 base 系坐标）
5. **求解真机 IK**：把方块 base 坐标填入 x/y/z，pitch=180（向下抓取）→ 求解
6. **看 TCP 对比**：目标 vs IK 后 vs 实际 TCP，误差多大
7. **孪生模拟**：IK 关节角先摆到模型上（不真机动），确认姿态对不对
8. **下发真机执行**：确认无误后下发，看 cmd vs actual 偏差
9. **看能否抓到**：几何判定（夹爪开口能否包住方块）

### 4.3 关键坑（调试经验）

- **pitch 单位**：前端输入是**度**（180=向下），后端转**弧度**。若直接传 180 rad 会报 "Both elbow configurations exceed joint limits"
- **深度偏小 ~26%**：实测该 HP60C 深度值系统性偏小（真实斜距/读数≈1.26）。反投影坐标偏近、z 偏高。需要时加深度缩放补偿
- **光学外参标定**：`camera_depth_optical_joint` 的 `y=0.0165` 是标定值，改它要**同步三份 URDF**（`simulations/car1_description`、`08_twin_debug/static`、`test/car1_web_server`）
- **/joint_states 默认读缓存**：显示的是"指令值"非"实际值"。孪生启动时会调 `refresh_positions` 读回真实位姿；指令后也会自动读回
- **arm_controller 必须启动**：否则"下发真机执行"不生效（话题无人订阅）
- **base_link vs base_footprint**：`/joint_states` 用 base_link，FK/IK 用 base_footprint，差 0.029m z。检测点显示要补偿

## 5. 坐标系约定（关键）

- 前端孪生场景 = **base_footprint 系**；`robot` 父节点 = odom→base_footprint 位姿
- FK/IK（car1_kinematics）从 base_footprint 起算
- **相机挂在 arm_link4 下**（随机械臂转）——物品坐标会随臂姿变化，这是定位不准的潜在来源
- pitch 约定：0=竖直向上、+90°=水平向前、180°=竖直向下（以 ik_analytical 代码为准）
- 相机话题 BEST_EFFORT；深度 16UC1 毫米

## 6. 文件

- `twin_bridge_node.py` —— 中继节点（rclpy + Flask + SocketIO），真机数据 → 前端；含 FK/IK/点读/主动查询
- `static/index.html` —— 前端孪生（Three.js + socket.io）
- `launch/twin_debug.launch.py`、`run_twin_debug.sh` —— 一键启动
- `config/twin_debug.yaml` —— 参数说明
