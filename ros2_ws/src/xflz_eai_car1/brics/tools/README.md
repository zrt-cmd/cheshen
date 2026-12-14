# brics 建图质量测试用例

> 针对建图问题 A（旋转漂移/重影/方向）、问题 B（墙厚）的可执行测试用例，每个用例都带判断依据。
> 对应 `brics/TODO.md` 〇.3 判据表。

## 测试用例 1：地图静态质量分析

**脚本**：`tools/analyze_map.py`

```bash
cd /home/iflytek/ros2_ws/src/xflz_eai_car1/brics
python3 tools/analyze_map.py maps/brics_field_BEFORE   # <map_prefix>，不含扩展名
```

**检测项与判断依据**：

| 检测项 | 对应问题 | 输出指标 | 判断依据 |
|--------|---------|---------|---------|
| 墙厚 | B（墙厚/双墙） | `max wall` / `avg wall` / `thick runs(>3px)` | max ≤ 0.12m（≤2px）→ 无双墙；>0.15m 或 thick runs>0 → 双墙/厚墙 |
| 墙角夹角 | A（旋转漂移） | `typical corner angle` | 88~92° → 正常；偏差 >2° → 旋转漂移 |
| 场地尺寸 | 建图覆盖率 | `Size` vs 真实场地 3.6×1.8m | 明显偏小 → 未探索区域多（unknown 占比大） |
| 像素分布 | 覆盖率 | occupied/free/unknown 占比 | unknown 占比高 → 建图没走完 |

**已知局限**：地图过小（<100px）时 Hough 墙角检测可能受噪声影响，结论需结合 rosbag 分析交叉验证。

## 测试用例 2：rosbag 离线分析

**脚本**：`tools/analyze_bag.py`

```bash
cd /home/iflytek/ros2_ws/src/xflz_eai_car1/brics
python3 tools/analyze_bag.py ~/ros2_ws/logs/mapping/before   # <bag目录>
```

**检测项与判断依据**：

| 检测项 | 对应问题 | 输出指标 | 判断依据 |
|--------|---------|---------|---------|
| IMU 静态零偏 | A2 | `mean gyro_z while static` | \|bias\| < 0.01 rad/s → 正常；≥0.01 → 零偏残留 |
| 旋转方向一致性 | A4/安装 | `imu vs filtered agree` 等 | 均 ≥95% → 方向一致；<95% → 方向错配 |
| EKF 旋转跟随 | A3 | filtered vs imu_raw 幅度 | filtered ≈ imu_raw → EKF 用 IMU（正确）；≈ odom_raw → EKF 信轮式（问题） |

**要求**：bag 里必须有**明显的旋转段**（|yaw-rate| > 0.1 rad/s 至少 30 个采样），否则结果不可靠，需用实时闭环验证（TODO 任务 3）补充。建议录 bag 时覆盖：原地旋转几圈、直行往返、绕场一圈。

**补充**：录 bag 时建议加录 `/cmd_vel`（本次 Before 未录，方向对比 cmd_vel 缺失）。

## 判据结果对比（2026-08-17）

### Before 基线

| 检测项 | 结果 | 判定 |
|--------|------|------|
| IMU 静态零偏 | -0.0036 rad/s | ✅ 正常（<0.01） |
| 旋转方向 imu vs filtered | 100% | ✅ 一致 |
| 旋转方向 imu vs odom | 94% | ⚠️ 麦轮打滑，属预期 |
| EKF 旋转跟随 | filtered 0.298 ≈ imu 0.297 | ✅ 正确用 IMU |
| 墙角夹角 | **75°** | ❌ 偏离 90°（旋转漂移量化证据） |
| 墙厚 | 单墙 0.05m | ✅ 无双墙 |
| 覆盖率 | 4.15×2.45m，右侧大片 unknown | ⚠️ 建图未走完 |

**初步结论**：IMU 链路（零偏/方向/EKF 跟随）正常；**墙角 75° 是旋转角度误差的量化证据**——方向对但角度累计偏，指向雷达畸变（A1）或角速度 scale 误差（A5），需通过畸变隔离实验（任务 4）进一步定位。

### SLOW2 最终结果（慢速建图 + 绕场闭环，正式地图）

| 检测项 | 结果 | 判定 |
|--------|------|------|
| IMU 静态零偏 | -0.0066 rad/s | ✅ 正常（<0.01） |
| 旋转方向 imu vs filtered | 100% | ✅ 一致 |
| 旋转方向 imu vs odom | 88% | ⚠️ 麦轮打滑，属预期（EKF 已兜底） |
| EKF 旋转跟随 | filtered 0.295 ≈ imu 0.295 | ✅ 正确用 IMU |
| 墙角夹角 | **90°** | ✅ 达标（88~92） |
| 墙厚 | 主墙 1-2px(0.05-0.10m)，无双重墙 | ✅ 无双墙 |
| 覆盖率 | 3.65×1.95m，unknown **4.8%** | ✅ 覆盖全部功能区 |
| 轨迹 | 15.2m，绕场闭环，yaw 累计 -345° | ✅ 回环形成 |

**最终结论**：雷达健康、IMU/EKF 链路正常；问题 A（墙角 75°→90°）与问题 B（无双墙）**均闭环**。
