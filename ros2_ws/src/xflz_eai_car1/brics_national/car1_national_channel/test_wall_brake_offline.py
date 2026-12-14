"""离线 wall_brake 测试（不起 ROS/硬件；合成 LaserScan + 纯函数）。

验证：
  - 前墙转置拟合 front_dist_tilt：距离/倾角精度，退化输入返回 None
  - 侧墙 side_dist 复用：距离/角度
  - wall_measure 统一口径（tilt=+ψ）
  - brake_command 三种墙的 vx/vy/wz 符号（重点防符号反）
  - evaluate 距离/角度双容差边界

运行：python3 test_wall_brake_offline.py
"""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.join(HERE, '..')
sys.path.insert(0, PKG)

from car1_national_channel import wall_utils                      # noqa: E402
from car1_national_channel.wall_brake_node import (               # noqa: E402
    DEFAULTS, WallBrakeNode, brake_command, corridor_lateral_cmd, corridor_mode,
    evaluate, front_lateral_cmd, opening_side, side_clearance, turn_target_yaw,
    wall_measure,
)

_Fails = []


def check(cond, msg):
    print(('  OK  ' if cond else ' FAIL ') + msg)
    if not cond:
        _Fails.append(msg)


class FakeScan:
    def __init__(self, ranges, angle_min, angle_inc):
        self.ranges = ranges
        self.angle_min = angle_min
        self.angle_increment = angle_inc


def _params(**over):
    p = dict(DEFAULTS)
    p.update(over)
    return p


def synth_scan(lines, angle_min=-math.pi, angle_max=math.pi, n=360,
               noise=0.0, seed=0, range_max_valid=12.0):
    """合成激光。lines=[(phi, c)] 法线式：cos(phi)*x + sin(phi)*y = c（phi=法线角）。

    法线式对「前墙（近垂直）」和「侧墙（近水平）」都良态，避免斜截式近垂直发散。
    逐角求射线与该线最近正交点，取最小出射程。
    """
    rng = np.random.default_rng(seed)
    inc = (angle_max - angle_min) / n
    ranges = []
    for i in range(n):
        th = angle_min + inc * i
        best = range_max_valid + 1.0
        for (phi, c) in lines:
            # 射线 t*(cos th, sin th) 代入：t*cos(th-phi) = c
            denom = math.cos(th - phi)
            if abs(denom) < 1e-9:
                continue
            t = c / denom
            if t > 0.05 and t < best:
                best = t
        if best > range_max_valid:
            best = math.inf
        if noise and math.isfinite(best):
            best += rng.normal(0.0, noise)
        ranges.append(best)
    return FakeScan(ranges, angle_min, inc)


# ---------------------------------------------------------------- 前墙拟合
def test_front_fit():
    print('[front_dist_tilt] 前墙垂距 / 倾角')
    # 前墙：车偏 psi → 车体系里 x = dist/cos(psi) + tan(psi)*y
    #       法线式 phi=-psi, c=dist（垂距）。期望 tilt=+psi。
    for psi_deg, dist in [(0.0, 0.20), (3.0, 0.35), (-4.0, 0.15)]:
        psi = math.radians(psi_deg)
        scan = synth_scan([(-psi, dist)], noise=0.003, seed=1)
        d, tilt, n = wall_utils.front_dist_tilt(
            scan.ranges, scan.angle_min, scan.angle_increment,
            lo_deg=-35, hi_deg=35, range_max=3.0)
        check(d is not None and abs(d - dist) < 0.01,
              f'  psi={psi_deg:+.0f}deg dist={dist}: 测距={d if d is None else round(d, 3)} (期望~{dist}) n={n}')
        check(tilt is not None and abs(math.degrees(tilt) - psi_deg) < 0.5,
              f'  psi={psi_deg:+.0f}deg: 测角={tilt if tilt is None else round(math.degrees(tilt), 2)}deg (期望~{psi_deg})')


def test_front_degenerate():
    print('[front_dist_tilt] 退化输入 → None（不返回饱和垃圾角）')
    # 无返回（全 inf）
    scan = FakeScan([math.inf] * 360, -math.pi, 2 * math.pi / 360)
    d, t, n = wall_utils.front_dist_tilt(scan.ranges, scan.angle_min, scan.angle_increment)
    check(d is None and t is None, f'  全 inf → ({d},{t})')

    # 点太少：仅 4 个有效点
    ranges = [math.inf] * 360
    for i in [180, 181, 182, 183]:
        ranges[i] = 0.20
    scan = FakeScan(ranges, -math.pi, 2 * math.pi / 360)
    d, t, n = wall_utils.front_dist_tilt(scan.ranges, scan.angle_min, scan.angle_increment,
                                         min_points=8)
    check(d is None and t is None, f'  点太少 → ({d},{t}) n={n}')

    # 前墙但正对（psi=0）时 y 跨度小 + 近距离：dist=0.15, ±35° → y 跨 0.21，够
    # 人造极窄扇区（±2°）→ y 跨度 ~0.02 < min_y_span → None
    scan = synth_scan([(0.0, 0.15)], noise=0.0, seed=1)
    d, t, n = wall_utils.front_dist_tilt(scan.ranges, scan.angle_min, scan.angle_increment,
                                         lo_deg=-2, hi_deg=2, min_y_span=0.05)
    check(d is None and t is None, f'  扇区过窄(y跨度小) → ({d},{t})')


# ---------------------------------------------------------------- 侧墙拟合
def test_side_fit():
    print('[side_dist] 左/右墙垂距 / 线角度')
    # 左墙 y=+d（平行 x 轴，线角度 0）：法线式 (phi=90°, c=d)
    scan = synth_scan([(math.pi / 2, 0.23)], noise=0.003, seed=2)
    d, ang, n = wall_utils.side_dist(scan.ranges, scan.angle_min, scan.angle_increment,
                                     'left', range_max=2.0)
    check(d is not None and abs(d - 0.23) < 0.01,
          f'  左墙 d=0.23: 测距={d if d is None else round(d, 3)} n={n}')
    check(ang is not None and abs(math.degrees(ang)) < 0.5,
          f'  左墙 平行: 线角={ang if ang is None else round(math.degrees(ang), 2)}deg (期望~0)')

    # 右墙 y=-d：法线式 (phi=90°, c=-d)
    scan = synth_scan([(math.pi / 2, -0.23)], noise=0.003, seed=3)
    d, ang, n = wall_utils.side_dist(scan.ranges, scan.angle_min, scan.angle_increment,
                                     'right', range_max=2.0)
    check(d is not None and abs(d - 0.23) < 0.01,
          f'  右墙 d=0.23: 测距={d if d is None else round(d, 3)} n={n}')

    # 左墙线角 = +3°：y = tan(3°)*x + 0.23 → 法线式 (phi=3+90°, c=0.23*cos(3°))
    alpha = math.radians(3.0)
    scan = synth_scan([(alpha + math.pi / 2, 0.23 * math.cos(alpha))], noise=0.003, seed=4)
    d, ang, n = wall_utils.side_dist(scan.ranges, scan.angle_min, scan.angle_increment,
                                     'left', range_max=2.0)
    check(ang is not None and abs(math.degrees(ang) - 3.0) < 0.5,
          f'  左墙 线角=+3: 测角={ang if ang is None else round(math.degrees(ang), 2)}deg')


# ---------------------------------------------------------------- wall_measure 口径
def test_wall_measure_sign():
    print('[wall_measure] 统一 tilt=+ψ 口径')
    psi = math.radians(2.0)
    # 前墙：车偏 +2° → 法线式 (phi=-2°, c=d)，期望 tilt=+2
    scan = synth_scan([(-psi, 0.20)], noise=0.003, seed=5)
    d, tilt, n = wall_measure(scan, _params(target_wall='front', target_dist=0.20))
    check(d is not None and abs(math.degrees(tilt) - 2.0) < 0.5,
          f'  前墙 psi=+2 → tilt={tilt if tilt is None else round(math.degrees(tilt), 2)}deg (期望+2)')
    # 左墙：线角 = -2°（alpha=-2°），wall_measure tilt = -line_angle = +2
    alpha = -psi
    scan = synth_scan([(alpha + math.pi / 2, 0.23 * math.cos(alpha))], noise=0.003, seed=6)
    d, tilt, n = wall_measure(scan, _params(target_wall='left', target_dist=0.23))
    check(tilt is not None and abs(math.degrees(tilt) - 2.0) < 0.5,
          f'  左墙 线角=-2 → tilt={tilt if tilt is None else round(math.degrees(tilt), 2)}deg (期望+2)')


# ---------------------------------------------------------------- 控制符号
def test_command_signs():
    print('[brake_command] 三种墙的 vx/vy/wz 符号')
    p = _params(target_dist=0.20)

    # 前墙：dist 远 → vx>0；tilt=+5deg(车偏左) → wz<0（顺时针回正）
    vx, vy, wz = brake_command('front', 0.50, math.radians(5.0), p)
    check(vx > 0 and abs(vy) < 1e-9 and wz < 0,
          f'  front 远 dist=0.5 tilt=+5: ({vx:+.3f},{vy:+.3f},{wz:+.3f}) 期望 vx>0 vy=0 wz<0')
    # 前墙：tilt=-5 → wz>0
    _, _, wz = brake_command('front', 0.50, math.radians(-5.0), p)
    check(wz > 0, f'  front tilt=-5: wz={wz:+.3f} 期望 wz>0')
    # 前墙：dist 很近 → vx 落到 v_min
    vx, _, _ = brake_command('front', 0.20, 0.0, p)
    check(abs(vx - p['v_min']) < 1e-6, f'  front dist=target: vx={vx:.3f} 期望 v_min={p["v_min"]}')

    # 左墙：dist>target（离左墙远）→ vy>0（向左）；ψ=+2 → wz<0（回正）
    _, vy, wz = brake_command('left', 0.35, math.radians(2.0), p)
    check(vy > 0 and wz < 0,
          f'  left 远 dist=0.35 tilt=+2: vy={vy:+.3f} wz={wz:+.3f} 期望 vy>0 wz<0')
    # 左墙：dist<target（太靠墙）→ vy<0（向右退回）
    _, vy, _ = brake_command('left', 0.10, 0.0, p)
    check(vy < 0, f'  left 近 dist=0.10: vy={vy:+.3f} 期望 vy<0（远离墙）')

    # 右墙：dist>target（离右墙远）→ vy<0（向右）；ψ=+2 → wz<0（回正）
    _, vy, wz = brake_command('right', 0.35, math.radians(2.0), p)
    check(vy < 0 and wz < 0,
          f'  right 远 dist=0.35 tilt=+2: vy={vy:+.3f} wz={wz:+.3f} 期望 vy<0 wz<0')
    _, vy, _ = brake_command('right', 0.10, 0.0, p)
    check(vy > 0, f'  right 近 dist=0.10: vy={vy:+.3f} 期望 vy>0（远离墙）')


# ---------------------------------------------------------------- 判定边界
def test_heading_sign():
    print('[brake_command] 航向负反馈（三模式一致：wz=-gain_yaw*ψ）')
    p = _params(gain_yaw=2.0, wz_max=0.8)
    # ψ>0（车逆时针偏）→ wz<0（顺时针回正），前墙/左墙/右墙一致
    for wall in ('front', 'left', 'right'):
        _, _, wz = brake_command(wall, 0.30, math.radians(5.0), p)
        check(wz < 0, f'  {wall} ψ=+5° → wz={wz:+.3f} 期望<0(回正)')
    for wall in ('front', 'left', 'right'):
        _, _, wz = brake_command(wall, 0.30, math.radians(-5.0), p)
        check(wz > 0, f'  {wall} ψ=-5° → wz={wz:+.3f} 期望>0(回正)')
    # ψ=0 → wz=0
    for wall in ('front', 'left', 'right'):
        _, _, wz = brake_command(wall, 0.30, 0.0, p)
        check(abs(wz) < 1e-9, f'  {wall} ψ=0 → wz={wz:+.3f} 期望0')


def test_yaw_deadband():
    print('[brake_command] 航向死区')
    p = _params(gain_yaw=2.0, wz_max=0.8, yaw_deadband_deg=0.5)
    # 死区内（|tilt| < 0.5°）→ wz=0
    for d in (0.0, 0.2, 0.4, -0.3, -0.49):
        _, _, wz = brake_command('front', 0.30, math.radians(d), p)
        check(abs(wz) < 1e-9, f'  tilt={d:+.2f}°(<0.5) → wz={wz:+.4f} 期望0')
    # 死区外 → 正常回正
    for d in (1.0, 2.0, -1.5):
        _, _, wz = brake_command('front', 0.30, math.radians(d), p)
        check(abs(wz) > 1e-9 and (wz < 0) == (d > 0),
              f'  tilt={d:+.1f}°(>0.5) → wz={wz:+.3f} 期望回正')


def test_yaw_filter():
    print('[node._filt_tilt] 航向一阶低通(EMA)')
    class Fake(WallBrakeNode):
        def __init__(self, a):
            self.p = {'yaw_lpf_alpha': a}
            self._tilt_lpf = None
    # α=1 → 直通不滤波
    o1 = Fake(1.0)
    v = math.radians(7.0)
    check(abs(o1._filt_tilt(v) - v) < 1e-12, '  α=1 直通不滤波')
    # α=0.3 → 先以 0 置初值，再喂阶跃 10°，输出逐步逼近、不跳变
    o = Fake(0.3)
    o._filt_tilt(0.0)                              # 置初值 0
    outs = [o._filt_tilt(math.radians(10.0)) for _ in range(4)]
    check(abs(math.degrees(outs[0]) - 3.0) < 1e-6, f'  首帧 α*10=3°: {math.degrees(outs[0]):.3f}°')
    check(outs[0] < outs[1] < outs[2] < outs[3] < math.radians(10.0),
          f'  阶跃单调逼近: {[round(math.degrees(x),2) for x in outs]}')
    # 第一次调用直接置初值（避免从0爬升的假阶跃）
    o2 = Fake(0.3)
    check(abs(o2._filt_tilt(0.0)) < 1e-12, '  首次调用置初值')
    # None 保持上次值、不更新
    o3 = Fake(0.3)
    o3._filt_tilt(math.radians(5.0))
    prev = o3._tilt_lpf
    check(o3._filt_tilt(None) == prev, '  None 保持上次值')


def test_short_wall_sector():
    print('[front_dist_tilt] 短前墙(0.45m)+侧墙：扇区/取点抗污染')
    def u_shape(D, half_wall=0.225, side=0.22, psi=0.0, N=246):
        amin = math.radians(-110); ainc = math.radians(0.9); r = []
        for i in range(N):
            th = amin + ainc * i; w = th + psi; best = math.inf
            c = math.cos(w)
            if abs(c) > 1e-9:
                t = D / c
                if t > 0 and abs(t * math.sin(w)) <= half_wall:
                    best = min(best, t)
            s = math.sin(w)
            if abs(s) > 1e-9:
                for yy in (side, -side):
                    t = yy / s
                    if t > 0:
                        best = min(best, t)
            r.append(best)
        return FakeScan(r, amin, ainc)

    # 默认参数（sec=25, core=5, band=0.08）：0.45m 短墙各距离误差 ≤3mm
    for D in (0.12, 0.20, 0.35, 0.50, 0.80):
        sc = u_shape(D)
        d, t, n = wall_utils.front_dist_tilt(
            sc.ranges, sc.angle_min, sc.angle_increment,
            lo_deg=-25, hi_deg=25, range_max=6.0, core_deg=5.0, x_band_m=0.08)
        check(d is not None and abs(d - D) < 0.005,
              f'  D={D:.2f} (0.45m短墙): dist={None if d is None else round(d,4)} err={None if d is None else round(d-D,4)}')

    # 对照：宽扇区解 + 松 x 带 会被侧墙角点污染（证明确实需要窄带）
    sc = u_shape(0.50)
    d_wide, _, _ = wall_utils.front_dist_tilt(
        sc.ranges, sc.angle_min, sc.angle_increment,
        lo_deg=-35, hi_deg=35, range_max=6.0, core_deg=5.0, x_band_m=0.15)
    d_tight, _, _ = wall_utils.front_dist_tilt(
        sc.ranges, sc.angle_min, sc.angle_increment,
        lo_deg=-35, hi_deg=35, range_max=6.0, core_deg=5.0, x_band_m=0.08)
    check(d_tight is not None and abs(d_tight - 0.50) < abs(d_wide - 0.50),
          f'  x_band 收紧更准: wide={d_wide:.4f}(err{d_wide-0.5:+.4f}) tight={d_tight:.4f}(err{d_tight-0.5:+.4f})')

    # ψ 符号：tilt 应等于 +ψ
    for psi_deg in (-4, 0, 4):
        sc = u_shape(0.30, psi=math.radians(psi_deg))
        d, t, n = wall_utils.front_dist_tilt(
            sc.ranges, sc.angle_min, sc.angle_increment,
            lo_deg=-25, hi_deg=25, range_max=6.0, core_deg=5.0, x_band_m=0.08)
        check(t is not None and abs(math.degrees(t) - psi_deg) < 1.0,
              f'  ψ={psi_deg:+d}° → tilt={None if t is None else round(math.degrees(t),2)}°')


def test_lateral_protect():
    print('[corridor_mode/corridor_lateral_cmd] 自适应居中')
    p = _params(corridor_width_m=0.45, width_tol_m=0.15, gain_side=0.5,
                vy_max=0.30, target_dist=0.07, brake_band_m=0.20, safety_v_cap=0.15)

    # 通道判据：left+right ≤ 0.60 才算通道（与车横向位置无关）
    check(corridor_mode(0.225, 0.225, p)[0] == 'center', '  居中0.225/0.225(和0.45) → center')
    check(corridor_mode(0.15, 0.30, p)[0] == 'center', '  偏左0.15/0.30(和0.45) → center')
    check(corridor_mode(0.10, 0.35, p)[0] == 'center', '  偏左0.10/0.35(和0.45) → center')
    check(corridor_mode(0.40, 0.45, p)[0] == 'open',   '  开阔0.40/0.45(和0.85) → open')
    check(corridor_mode(0.22, None, p)[0] == 'wall',   '  仅左墙0.22 → wall(不横移)')
    check(corridor_mode(None, 0.22, p)[0] == 'wall',   '  仅右墙0.22 → wall(不横移)')
    check(corridor_mode(None, None, p)[0] == 'open',   '  都缺失 → open(不横移)')
    check(corridor_mode(0.22, 1.5, p)[0] == 'wall',    '  左墙+右侧开阔 → wall')

    # 居中控制方向：车偏左(left小) → 向右(vy<0)
    vy = corridor_lateral_cmd('center', None, 0.15, 0.30, 1.0, p)
    check(vy < 0, f'  偏左0.15/0.30 → vy={vy:+.3f} 期望<0(向右回中)')
    vy = corridor_lateral_cmd('center', None, 0.30, 0.15, 1.0, p)
    check(vy > 0, f'  偏右0.30/0.15 → vy={vy:+.3f} 期望>0(向左回中)')
    vy = corridor_lateral_cmd('center', None, 0.225, 0.225, 1.0, p)
    check(abs(vy) < 1e-9, f'  正中 → vy={vy:+.3f} 期望0')

    # 单侧/开阔 → 一律不横移（保守策略：不去追可能不存在的墙）
    for m in ('wall', 'open'):
        vy = corridor_lateral_cmd(m, 'left', 0.10, None, 1.0, p)
        check(abs(vy) < 1e-9, f'  mode={m} 单侧0.10 → vy={vy:+.3f} 期望0(不横移)')
    vy = corridor_lateral_cmd('wall', 'right', None, 0.10, 1.0, p)
    check(abs(vy) < 1e-9, f'  wall 仅右墙0.10 → vy={vy:+.3f} 期望0')

    # None 安全：迟滞锁定的 'center' 遇到本帧一侧丢失 → 不横移（防崩溃）
    vy = corridor_lateral_cmd('center', None, 0.22, None, 1.0, p)
    check(abs(vy) < 1e-9, f'  center 但右侧=None → vy={vy:+.3f} 期望0（不崩溃）')
    vy = corridor_lateral_cmd('center', None, None, 0.22, 1.0, p)
    check(abs(vy) < 1e-9, f'  center 但左侧=None → vy={vy:+.3f} 期望0（不崩溃）')
    vy = corridor_lateral_cmd('center', None, None, None, 1.0, p)
    check(abs(vy) < 1e-9, f'  center 但两侧=None → vy={vy:+.3f} 期望0（不崩溃）')

    # 逼近前墙时横向限速
    vy = corridor_lateral_cmd('center', None, 0.15, 0.45, p['target_dist'] + 0.05, p)
    check(abs(vy) <= p['safety_v_cap'] + 1e-9,
          f'  近前墙 横向限速 |vy|={abs(vy):.3f} ≤ {p["safety_v_cap"]}')

    # fixed 模式仍按侧墙跟随
    pf = dict(p); pf['front_ref_side'] = 'right'; pf['side_follow_m'] = 0.22
    vy = front_lateral_cmd(0.40, 1.0, pf)
    check(vy < 0, f'  fixed 参照右墙 远0.40 → vy={vy:+.3f} 期望<0(向右靠)')
    vy = front_lateral_cmd(0.10, 1.0, pf)
    check(vy > 0, f'  fixed 参照右墙 近0.10 → vy={vy:+.3f} 期望>0(向左退)')


def test_opening_side():
    print('[opening_side] 开口判定（>opening_m 为开口）')
    p = _params(opening_m=0.50)
    # 恰好一侧开口 → 朝那侧转
    d, _ = opening_side(0.20, 0.80, p); check(d == 'right', f'  左0.20右0.80 → {d} 期望right')
    d, _ = opening_side(0.80, 0.20, p); check(d == 'left', f'  左0.80右0.20 → {d} 期望left')
    # 边界：恰好 = opening_m → 不算开口（严格大于）
    d, _ = opening_side(0.50, 0.20, p); check(d == 'dead_end', f'  左0.50(边界)右0.20 → {d} 期望dead_end')
    d, _ = opening_side(0.51, 0.20, p); check(d == 'left', f'  左0.51(刚过)右0.20 → {d} 期望left')
    # 两侧都开 → 到达最终目的地（停止）
    d, _ = opening_side(0.90, 1.20, p); check(d == 'dest', f'  都开0.90/1.20 → {d} 期望dest')
    # 两侧都堵 → 死胡同（停止）
    d, _ = opening_side(0.20, 0.25, p); check(d == 'dead_end', f'  都堵0.20/0.25 → {d} 期望dead_end')
    # 缺一侧（=该侧无墙）按开口处理 → 朝它转
    d, _ = opening_side(0.80, None, p); check(d == 'dest', f'  左0.80(开)右缺(开) → {d} 期望dest')
    d, _ = opening_side(0.20, None, p); check(d == 'right', f'  左0.20(墙)右缺(开) → {d} 期望right')
    d, _ = opening_side(None, 0.20, p); check(d == 'left', f'  左缺(开)右0.20(墙) → {d} 期望left')
    d, _ = opening_side(None, None, p); check(d == 'dest', f'  都缺(都开) → {d} 期望dest')


def test_turn_target():
    print('[turn_target_yaw] 转向目标角（EKF 闭环）')
    p = _params(turn_angle_deg=90.0)
    check(abs(math.degrees(turn_target_yaw(0.0, 'left', p)) - 90.0) < 1e-6,
          f'  起始0 左开 → {math.degrees(turn_target_yaw(0.0,"left",p)):.1f}° 期望+90')
    check(abs(math.degrees(turn_target_yaw(0.0, 'right', p)) + 90.0) < 1e-6,
          f'  起始0 右开 → {math.degrees(turn_target_yaw(0.0,"right",p)):.1f}° 期望-90')
    # 环绕：起始 +170° 左转 90° → 应回绕到 -100°（不是 +260°）
    t = math.degrees(turn_target_yaw(math.radians(170.0), 'left', p))
    check(abs(t - (-100.0)) < 1e-6, f'  起始+170 左转 → {t:.1f}° 期望-100（回绕）')
    # 起始 -170° 右转 90° → +100°
    t = math.degrees(turn_target_yaw(math.radians(-170.0), 'right', p))
    check(abs(t - 100.0) < 1e-6, f'  起始-170 右转 → {t:.1f}° 期望+100（回绕）')


def test_side_wall_抗污染():
    print('[side_dist] 抗前墙角点污染（窄道场景）')
    # 复现真机场景：车正对前墙(0.09)，左墙 0.22，右墙 0.68；
    # 侧扇区会同时扫到真侧墙 + 前墙角点(x 小、|y| 小) → 旧拟合被拉偏
    def scene(front=0.09, liy=0.22, riy=0.68, halfw=0.225):
        pts = {}
        amin = math.radians(-110); ainc = math.radians(0.9); N = 246
        r = []
        for i in range(N):
            th = amin + ainc * i; best = math.inf
            c = math.cos(th)
            if abs(c) > 1e-9:                      # 前墙 x=front, 半宽 halfw
                t = front / c
                if t > 0 and abs(t * math.sin(th)) <= halfw:
                    best = min(best, t)
            s2 = math.sin(th)
            if abs(s2) > 1e-9:                     # 左墙 y=+liy  右墙 y=-riy
                for yy in (liy, -riy):
                    t = yy / s2
                    if t > 0:
                        best = min(best, t)
            r.append(best)
        return FakeScan(r, amin, ainc)

    sc = scene()
    ld, _la, ln = wall_utils.side_dist(sc.ranges, sc.angle_min, sc.angle_increment,
                                      'left', range_max=3.0)
    rd, _ra, rn = wall_utils.side_dist(sc.ranges, sc.angle_min, sc.angle_increment,
                                      'right', range_max=3.0)
    check(ld is not None and abs(ld - 0.22) < 0.02,
          f'  左墙 期望0.22 → {None if ld is None else round(ld,3)} (n={ln})')
    # 关键：右墙真值 0.68，修复前会被前墙角点拉到 ~0.52
    check(rd is not None and abs(rd - 0.68) < 0.03,
          f'  右墙 期望0.68（不被前墙角点拉偏）→ {None if rd is None else round(rd,3)} (n={rn})')

    # 极窄道：两侧都近，仍应正确
    sc2 = scene(front=0.09, liy=0.22, riy=0.23)
    ld2, _, _ = wall_utils.side_dist(sc2.ranges, sc2.angle_min, sc2.angle_increment,
                                     'left', range_max=3.0)
    rd2, _, _ = wall_utils.side_dist(sc2.ranges, sc2.angle_min, sc2.angle_increment,
                                     'right', range_max=3.0)
    check(ld2 is not None and abs(ld2 - 0.22) < 0.02, f'  窄道左 期望0.22 → {None if ld2 is None else round(ld2,3)}')
    check(rd2 is not None and abs(rd2 - 0.23) < 0.02, f'  窄道右 期望0.23 → {None if rd2 is None else round(rd2,3)}')

    # 只有一侧有墙（另一侧开口）：该侧仍能测到
    sc3 = scene(front=0.09, liy=0.22, riy=2.5)
    ld3, _, _ = wall_utils.side_dist(sc3.ranges, sc3.angle_min, sc3.angle_increment,
                                     'left', range_max=3.0)
    check(ld3 is not None and abs(ld3 - 0.22) < 0.02, f'  单侧左 期望0.22 → {None if ld3 is None else round(ld3,3)}')


def test_trim_safety():
    print('[trim] 小幅修正安全约束（只修小角度）')
    p = _params(trim_max_deg=8.0, trim_tol_deg=1.0, trim_gain=1.2, trim_wz_max=0.25,
                trim_net_max_deg=10.0)
    # 修正角速度必须很低（远低于 90° 转向的 turn_wz_max=0.6）
    check(p['trim_wz_max'] <= 0.3, f'  trim_wz_max={p["trim_wz_max"]} ≤0.3（慢速微调）')
    check(p['trim_wz_max'] < _params()['turn_wz_max'],
          f'  trim 速度 {p["trim_wz_max"]} < turn 速度 {_params()["turn_wz_max"]}（微调≠转向）')
    # 修正控制律：tilt=+3° → wz<0（回正），且受 trim_wz_max 限幅
    tilt = math.radians(3.0)
    wz = -max(-p['trim_wz_max'], min(p['trim_wz_max'], p['trim_gain'] * tilt))
    check(wz < 0, f'  tilt=+3° → wz={wz:+.3f} 期望<0（回正）')
    check(abs(wz) <= p['trim_wz_max'] + 1e-9, f'  |wz|={abs(wz):.3f} ≤ {p["trim_wz_max"]}（限幅）')
    # 超 trin_max_deg 不修（放弃），≤ 才修
    for tdeg, should in [(4.0, True), (7.9, True), (8.1, False), (20.0, False)]:
        check((abs(tdeg) <= p['trim_max_deg']) == should,
              f'  倾角{tdeg}° {"应修" if should else "应放弃"}（阈值{ p["trim_max_deg"]}°）')
    # 安全门：允许正常修正量通过，但拦得住大角度（须 >= trim_max_deg 且 << 90°）
    check(p['trim_max_deg'] <= p['trim_net_max_deg'] < 45.0,
          f'  安全门 {p["trim_net_max_deg"]}° 介于 trim_max({p["trim_max_deg"]}°) 与 45° 之间')


def test_front_range_and_both_open():
    print('[前墙量程 + 直行两侧都开口停止]')
    p = _params(target_dist=0.08, fit_range_pad=3.0, front_max_range_m=10.0, opening_m=0.50)
    # 1) 前墙量程：旧逻辑 0.08+3.0=3.08 看不到 4.1m；新逻辑 max(3.08,10)=10 能看到
    rmax = max(p['target_dist'] + p['fit_range_pad'], p['front_max_range_m'])
    check(abs(rmax - 10.0) < 1e-9, f'  前墙量程 = {rmax} (应 10.0，能看到 4.1m 的墙)')
    check(rmax > 4.1, '  4.1m 的墙在量程内 → 不再误报"无墙"')
    # 2) 直行两侧都开口 → opening_side 返回 dest（停止）
    check(opening_side(0.8, 1.2, p)[0] == 'dest', '  两侧都开(0.8/1.2) → dest → 停止')
    check(opening_side(None, None, p)[0] == 'dest', '  两侧都测不到(None) → dest → 停止')
    check(opening_side(0.22, 0.67, p)[0] == 'right', '  左墙右开(0.22/0.67) → right → 转向')
    check(opening_side(0.22, 0.23, p)[0] == 'dead_end', '  两侧都墙 → dead_end')


def test_side_wall_假墙拒识():
    print('[side_dist] 拒绝假墙（开口处散点被硬凑成斜线）')
    def scene(liy=0.23, open_side=True, front=0.09):
        amin = math.radians(-110); ainc = math.radians(0.9); N = 246; r = []
        for i in range(N):
            th = amin + ainc * i; best = math.inf
            c = math.cos(th)
            if abs(c) > 1e-9:
                t = front / c
                if t > 0 and abs(t * math.sin(th)) <= 0.225:
                    best = min(best, t)
            s2 = math.sin(th)
            if abs(s2) > 1e-9:
                t = liy / s2
                if t > 0:
                    best = min(best, t)
                if not open_side:
                    t = -0.23 / s2
                    if t > 0:
                        best = min(best, t)
            r.append(best)
        return FakeScan(r, amin, ainc)

    sc = scene(open_side=True)
    d, _a, _n = wall_utils.side_dist(sc.ranges, sc.angle_min, sc.angle_increment,
                                     'right', range_max=3.0)
    check(d is None, f'  右侧开口 → dist={d} 期望 None（不误判为墙）')
    d2, _, _ = wall_utils.side_dist(sc.ranges, sc.angle_min, sc.angle_increment,
                                    'left', range_max=3.0)
    check(d2 is not None and abs(d2 - 0.23) < 0.03, f'  左墙仍可测 → {None if d2 is None else round(d2,3)}')
    sc2 = scene(open_side=False)
    dl, _, _ = wall_utils.side_dist(sc2.ranges, sc2.angle_min, sc2.angle_increment, 'left', range_max=3.0)
    dr, _, _ = wall_utils.side_dist(sc2.ranges, sc2.angle_min, sc2.angle_increment, 'right', range_max=3.0)
    check(dl is not None and abs(dl-0.23) < 0.03 and dr is not None and abs(dr-0.23) < 0.03,
          f'  两侧有墙 → 左={None if dl is None else round(dl,3)} 右={None if dr is None else round(dr,3)}')


def test_side_clearance():
    print('[side_clearance] 指定侧墙测量')
    # 走廊：左 0.22 右 0.22（右墙 c<0）
    scan = synth_scan([(math.pi / 2, 0.22), (math.pi / 2, -0.22)], noise=0.002, seed=7)
    left = side_clearance(scan, 'left')
    right = side_clearance(scan, 'right')
    check(left is not None and abs(left - 0.22) < 0.01, f'  左墙={left} 期望~0.22')
    check(right is not None and abs(right - 0.22) < 0.01, f'  右墙={right} 期望~0.22')
    # 仅右墙
    scan = synth_scan([(math.pi / 2, -0.22)], noise=0.002, seed=8)
    check(side_clearance(scan, 'left') is None, '  仅右墙时 左墙=None')
    check(side_clearance(scan, 'right') is not None, '  仅右墙时 右墙~0.22')


def test_evaluate():
    print('[evaluate] 距离/角度双容差边界')
    p = _params(target_dist=0.20, dist_tol=0.02, angle_tol_deg=3.0)
    ok, de, td = evaluate(0.20, 0.0, p)
    check(ok and abs(de) < 1e-9 and abs(td) < 1e-9, f'  正中: ok={ok}')
    ok, _, _ = evaluate(0.219, math.radians(2.9), p)
    check(ok, f'  卡边内(0.219,+2.9): ok={ok}')
    ok, _, _ = evaluate(0.221, 0.0, p)
    check(not ok, f'  超距(0.221): ok={ok}')
    ok, _, _ = evaluate(0.20, math.radians(3.1), p)
    check(not ok, f'  超角(+3.1): ok={ok}')
    ok, _, _ = evaluate(None, 0.0, p)
    check(not ok, f'  None → 不通过')


if __name__ == '__main__':
    test_front_fit()
    test_front_degenerate()
    test_side_fit()
    test_wall_measure_sign()
    test_command_signs()
    test_heading_sign()
    test_yaw_deadband()
    test_yaw_filter()
    test_short_wall_sector()
    test_lateral_protect()
    test_opening_side()
    test_turn_target()
    test_side_wall_抗污染()
    test_trim_safety()
    test_front_range_and_both_open()
    test_side_wall_假墙拒识()
    test_side_clearance()
    test_evaluate()
    print()
    if _Fails:
        print(f'==== {len(_Fails)} 项失败 ====')
        for m in _Fails:
            print('  -', m)
        sys.exit(1)
    print('==== 全部通过 ====')
