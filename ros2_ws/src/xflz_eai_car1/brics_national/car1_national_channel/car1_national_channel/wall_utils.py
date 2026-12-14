"""纯数学工具：激光雷达墙距 / 墙线拟合（零 ROS 依赖，可单测）。

坐标系约定（base_link / laser_link，假设激光在车中心、x 前 y 左）：
  - 角度：0 = 正前，逆时针为正（ROS 约定，y 左）
  - 点 (x,y)，x=前方，y=左侧

墙线拟合：对给定角扇区内的激光点做最小二乘 y = a*x + b（**侧墙**，墙沿 x 延伸）。
  - line_angle()  ：线相对车轴夹角（弧度），用于航向修正
  - line_dist()   ：原点到线的有向垂直距离（线在 y>0 侧为正）

**前墙**（墙 ⟂ x 轴，x≈常数）不能用上面的 y=a*x+b，改用 front_dist_tilt()：
转置回归 x = a*y + b，返回垂距（雷达到墙）与倾角（0=最方正）。
"""
import math

import numpy as np


def polar_to_xy(ranges, angle_min, angle_inc, i):
    """第 i 个激光点转 base_link 坐标 (x,y)。range 无效返回 None。"""
    r = ranges[i]
    if r <= 0.0 or math.isinf(r) or math.isnan(r):
        return None
    theta = angle_min + angle_inc * i
    return (float(r * math.cos(theta)), float(r * math.sin(theta)))


def min_range_in_sector(ranges, angle_min, angle_inc, lo_deg, hi_deg,
                        range_max=None, range_min=None):
    """角扇区 [lo_deg, hi_deg]（度，0=前，逆时针正）内最小有效距离。"""
    lo = math.radians(lo_deg)
    hi = math.radians(hi_deg)
    best = None
    for i, r in enumerate(ranges):
        if r <= 0.0 or math.isinf(r) or math.isnan(r):
            continue
        if range_min is not None and r < range_min:
            continue
        if range_max is not None and r > range_max:
            continue
        th = angle_min + angle_inc * i
        if lo <= th <= hi:
            if best is None or r < best:
                best = r
    return best


def fit_wall_line(ranges, angle_min, angle_inc, lo_deg, hi_deg,
                  min_points=8, range_max=None):
    """拟合扇区墙线，返回 (a, b, n) 或 (None, None, 0)。"""
    pts = []
    for i, r in enumerate(ranges):
        if r <= 0.0 or math.isinf(r) or math.isnan(r):
            continue
        if range_max is not None and r > range_max:
            continue
        th = angle_min + angle_inc * i
        if math.radians(lo_deg) <= th <= math.radians(hi_deg):
            pts.append(polar_to_xy(ranges, angle_min, angle_inc, i))
    pts = [p for p in pts if p is not None]
    if len(pts) < min_points:
        return None, None, 0
    xs = np.array([p[0] for p in pts])
    ys = np.array([p[1] for p in pts])
    # y = a*x + b 最小二乘
    if len(xs) == 0:
        return None, None, 0
    denom = float(np.sum((xs - np.mean(xs)) ** 2))
    if abs(denom) < 1e-9:
        return None, None, 0
    a = float(np.sum((xs - np.mean(xs)) * (ys - np.mean(ys))) / denom)
    b = float(np.mean(ys) - a * np.mean(xs))
    return a, b, len(pts)


def line_angle(a):
    """线角度（弧度，相对车轴）。用于航向误差。"""
    return float(math.atan(a))


def line_dist(a, b):
    """原点到线 y=a*x+b 的有向垂直距离（line 在 y>0 侧为正）。"""
    return float(b / math.sqrt(1 + a * a))


def front_dist_tilt(ranges, angle_min, angle_inc, lo_deg=-35.0, hi_deg=35.0,
                    min_points=8, min_y_span=0.05, range_max=None,
                    core_deg=10.0, x_band_m=0.15, min_core=4):
    """拟合前墙，返回 (垂距, 倾角, 点数) 或 (None, None, 0)。

    前墙在激光系里 x≈常数，y=a*x+b 回归会因 x 方差≈0 退化成饱和垃圾斜率，
    故转置回归 x = a*y + b（对 y 求方差，前墙 y 跨度大，良态）。

      dist = b / sqrt(1+a^2)  ：雷达到墙的垂直距离（target_dist 用此口径）
      tilt = atan(a)          ：墙相对车体 x 轴的倾角，0 = 最方正

    窄道里 ±35° 扇区会同时打到前墙（x≈D，正前方）和左右侧墙（x 小、夹角大），
    三面垂直墙混在一起 → 单线拟合被残差护栏拒掉。故先取 ±core_deg 窄波束估
    前墙前向距离 D_core，再只留 x 在 [D_core-x_band, D_core+x_band] 的点（前墙的
    特征就是 x 近似常数）——侧墙点 x 小得多，被滤除。

    退化保护：点太少、y 跨度过小、最小二乘残差过大 → 返回 None（不返回饱和角）。
    """
    pts = []
    for i, r in enumerate(ranges):
        if r <= 0.0 or math.isinf(r) or math.isnan(r):
            continue
        if range_max is not None and r > range_max:
            continue
        th = angle_min + angle_inc * i
        if math.radians(lo_deg) <= th <= math.radians(hi_deg):
            pts.append(polar_to_xy(ranges, angle_min, angle_inc, i))
    pts = [p for p in pts if p is not None]
    if len(pts) < min_points:
        return None, None, 0

    # 核心窄波束估前墙前向距离（正前方几乎只会打到前墙）
    core = [p for p in pts if abs(math.atan2(p[1], p[0])) <= math.radians(core_deg)]
    if len(core) < int(min_core):
        return None, None, 0
    d_core = float(np.median([p[0] for p in core]))

    # 只留 x≈d_core 的点（前墙 x 近似常数；侧墙 x 远小于此）
    pts = [p for p in pts if abs(p[0] - d_core) <= x_band_m]
    if len(pts) < min_points:
        return None, None, 0

    xs = np.array([p[0] for p in pts])
    ys = np.array([p[1] for p in pts])
    y_span = float(np.max(ys) - np.min(ys))
    if y_span < min_y_span:
        return None, None, 0          # y 跨度过小 → 拟合不可靠
    denom = float(np.sum((ys - np.mean(ys)) ** 2))
    if denom < 1e-9:
        return None, None, 0
    a = float(np.sum((ys - np.mean(ys)) * (xs - np.mean(xs))) / denom)
    b = float(np.mean(xs) - a * np.mean(ys))
    # 残差护栏：残差均方根不应超过 y 跨度的 20%（防散点/墙面纹理噪声拟出假线）
    resid = xs - (a * ys + b)
    rms = float(math.sqrt(np.mean(resid ** 2)))
    if rms > 0.20 * y_span:
        return None, None, 0
    dist = b / math.sqrt(1.0 + a * a)
    tilt = math.atan(a)
    return dist, tilt, len(pts)


def fit_side_wall(ranges, angle_min, angle_inc, side, lo_deg=50.0, hi_deg=130.0,
                  range_max=None, bin_m=0.04, band_m=0.06, min_points=8,
                  max_side_tilt_deg=40.0):
    """拟合侧墙（抗前墙角点污染），返回 (a, b, n) 或 (None, None, 0)。

    侧墙扇区（车正对前墙时）会同时扫到：真的侧墙（|y|≈常数的一条线）+ 前墙的
    角点（x 很小、|y| 也小）。两组点混做最小二乘会被拉偏（实测右墙 0.68 被拉
    到 0.52）。故先用 **|y| 分布主峰**定位真墙（侧墙点密集在|y|≈墙距处），只对
    主峰带内的点做拟合，角点作为离群点被剔除。

    返回的线参数用原始坐标（左墙 y>0，右墙 y<0），由 side_dist 转正。
    """
    sgn = 1.0 if side == 'left' else -1.0
    if side == 'right':
        lo_deg, hi_deg = -hi_deg, -lo_deg
    pts = []
    for i, r in enumerate(ranges):
        if r <= 0.0 or math.isinf(r) or math.isnan(r):
            continue
        if range_max is not None and r > range_max:
            continue
        th = angle_min + angle_inc * i
        if math.radians(lo_deg) <= th <= math.radians(hi_deg):
            p = polar_to_xy(ranges, angle_min, angle_inc, i)
            if p is not None and p[1] * sgn > 0.0:     # 只留该侧的点
                pts.append(p)
    if len(pts) < min_points:
        return None, None, 0
    ys = np.array([p[1] for p in pts]) * sgn           # 转成"正=离该侧墙的距离"
    # |y| 直方图找主峰（真墙所在的距离带）
    ymax = float(ys.max())
    if ymax <= 0.0:
        return None, None, 0
    nb = max(1, int(ymax / bin_m) + 1)
    hist, edges = np.histogram(ys, bins=nb, range=(0.0, nb * bin_m))
    peak = int(hist.argmax())
    if hist[peak] < min_points:
        return None, None, 0
    center = 0.5 * (edges[peak] + edges[peak + 1])
    sel = np.abs(ys - center) <= band_m           # 只留主峰带内的点
    if int(sel.sum()) < min_points:
        return None, None, 0
    sel_pts = [p for p, keep in zip(pts, sel) if keep]
    xs = np.array([p[0] for p in sel_pts])
    yv = np.array([p[1] for p in sel_pts])
    denom = float(np.sum((xs - np.mean(xs)) ** 2))
    if abs(denom) < 1e-9:
        return None, None, 0
    a = float(np.sum((xs - np.mean(xs)) * (yv - np.mean(yv))) / denom)
    b = float(np.mean(yv) - a * np.mean(xs))
    # 有效性校验：侧墙在激光系里应大致平行于车身（线角≈0）。
    # 若拟合出近乎垂直的陡线（|角度|大），说明这侧根本没有墙——是开口，
    # 散点被硬凑成了一条斜线（实测会算出负距离，误判成"墙"）。
    if abs(math.atan(a)) > math.radians(max_side_tilt_deg):
        return None, None, 0
    # 残差护栏：残差 RMS 不应超过点云 x 跨度的 30%（防散点拟出假线）
    resid = yv - (a * xs + b)
    rms = float(math.sqrt(np.mean(resid ** 2)))
    x_span = float(np.max(xs) - np.min(xs))
    if x_span > 1e-9 and rms > 0.30 * x_span:
        return None, None, 0
    return a, b, len(sel_pts)


def side_dist(ranges, angle_min, angle_inc, side, range_max=None):
    """side='left'|'right'：拟合侧墙，返回 (距离, 线角度, 点数)。

    左侧墙目标在 y>0（正），右侧墙目标在 y<0（负，转正返回）。
    失败返回 (None, None, 0)。用 fit_side_wall 抗前墙角点污染。
    """
    a, b, n = fit_side_wall(ranges, angle_min, angle_inc, side, range_max=range_max)
    if a is None:
        return None, None, 0
    if side == 'left':
        return line_dist(a, b), line_angle(a), n
    else:  # right
        return -line_dist(a, b), line_angle(a), n
