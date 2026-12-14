"""LOCATE 搜索几何：据导航到位误差算工作带 + 用离线 FK 规划机械臂搜索档位。

纯函数、无 ROS 依赖（便于脚本/单测直接验证）。配置输入见 config/locate_search.yaml。

职责：
1. compute_search_range(cfg)   —— 误差合成 → 物块相对车的工作带(前方/横向/方向角) + 后退量 backup_m。
2. compute_sweep_plan(cfg)     —— 离线 FK：在 located_item 观察位基准上，规划 arm_joint1(横向)
   与 arm_joint4(纵向) 的搜索档位，使相机覆盖工作带。

坐标帧：全部用 base_footprint（与 arm/kinematics 的 IK/config 一致，见 config.py J1_origin 注释）。
"""
import math

import numpy as np


# ---------------------------------------------------------------------------
# 读取配置小工具
# ---------------------------------------------------------------------------

def _cfg_num(cfg, path, default):
    for key in path.split('.'):
        if isinstance(cfg, dict):
            if key not in cfg:
                return default
            cfg = cfg[key]
        elif isinstance(cfg, list) and key.isdigit():
            idx = int(key)
            if idx >= len(cfg):
                return default
            cfg = cfg[idx]
        else:
            return default
    try:
        return float(cfg)
    except (TypeError, ValueError):
        return default


def _cfg_list(cfg, path, default):
    for key in path.split('.'):
        if isinstance(cfg, dict):
            if key not in cfg:
                return default
            cfg = cfg[key]
        else:
            return default
    return cfg if isinstance(cfg, list) else default


# ---------------------------------------------------------------------------
# 相机 FK（离线）：base_footprint → arm_link4（joint1-4 链）→ camera_mount/depth/optical
# ---------------------------------------------------------------------------

def _rmat_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def _rmat_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def _rmat_rpy(r, p, y):
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def _T(xyz, rpy=(0.0, 0.0, 0.0)):
    R = _rmat_rpy(*rpy)
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = xyz
    return T


def _Tm(R):
    T = np.eye(4)
    T[:3, :3] = R
    return T


# 相机相对 arm_link4 的固定外参（URDF fixed joints，一次合成）：
# camera_mount_joint / camera_depth_joint / camera_depth_optical_joint
_CAM_REL_ARM_LINK4 = (
    _T([-0.043626, -0.025127, 0.068237], [0.0, 0.0, -3.14038195])
    @ _T([-0.0002257, 0.00199994, 0.02494901], [-1.57079706, -1.57079266, -1.56958489])
    @ _T([0.0, 0.01655, 0.0], [-1.57079633, 0.0, -1.57079633])
)


def _fk_to_arm_link4(q1, q2, q3, q4):
    """base_footprint → arm_link4（joint1-4 转完）。链同 arm/kinematics/kinematics/fk.py。"""
    T = np.eye(4)
    T = T @ _T([0.0, 0.0, 0.029])
    T = T @ _T([0.046624, 0.0, 0.057])
    T = T @ _T([0.01, 0.0, 0.0435])
    T = T @ _Tm(_rmat_z(q1))
    T = T @ _T([0.000186, 0.025, 0.059467])
    T = T @ _Tm(_rmat_y(q2))
    T = T @ _T([-0.0009, 0.000249, 0.12614])
    T = T @ _Tm(_rmat_y(q3))
    T = T @ _T([-0.001266, 0.000249, 0.126138])
    T = T @ _Tm(_rmat_y(q4))
    return T


def camera_pose(q1, q2, q3, q4):
    """给定关节角(rad)，返回相机光学中心 base_footprint 位置 + 光轴方向(单位向量, base 系)。"""
    T = _fk_to_arm_link4(q1, q2, q3, q4) @ _CAM_REL_ARM_LINK4
    pos = np.array([T[0, 3], T[1, 3], T[2, 3]])
    zaxis = np.array([T[0, 2], T[1, 2], T[2, 2]])   # 光学帧 z = 光轴(前)
    return pos, zaxis / (np.linalg.norm(zaxis) + 1e-12)


def boresight_on_plane(q1, q2, q3, q4, plane_z=0.045):
    """相机光轴打到 z=plane_z 平面的 (x, y)（base_footprint）。光轴近乎水平/下俯时无效返回 None。"""
    pos, zaxis = camera_pose(q1, q2, q3, q4)
    if abs(zaxis[2]) < 1e-6 or (pos[2] - plane_z) * zaxis[2] >= 0:
        return None          # 光轴不下穿平面或近平行
    t = (plane_z - pos[2]) / zaxis[2]
    return float(pos[0] + t * zaxis[0]), float(pos[1] + t * zaxis[1])


# ---------------------------------------------------------------------------
# 层②：误差合成 → 工作带 + 后退量
# ---------------------------------------------------------------------------

def compute_search_range(cfg: dict, camera_hfov_deg=28.0) -> dict:
    """据 locate_search.yaml 计算工作带与后退量（随配置动态变，无硬编码数值）。

    返回:
      x_range / y_range / yaw_range: 物块相对车的前方/横向(m)/方向角(°)
      backup_m: 后退理论量（物块理论最近出现位若 < 盲区边界，退到边界所需）
    """
    nom_fwd = _cfg_num(cfg, 'nominal.forward_m', 0.30)
    nom_lat = _cfg_num(cfg, 'nominal.lateral_m', 0.0)
    lon = _cfg_num(cfg, 'arrival_error.longitudinal_m', 0.10)
    lat = _cfg_num(cfg, 'arrival_error.lateral_m', 0.08)
    yaw = math.radians(_cfg_num(cfg, 'arrival_error.yaw_deg', 15.0))
    min_fwd = _cfg_num(cfg, 'safety.min_forward_m', 0.20)

    backup_m = max(0.0, min_fwd - (nom_fwd - lon))

    xs, ys = [], []
    for xc in (-lon, lon):
        for yc in (-lat, lat):
            for th in (-yaw, yaw):
                X = (nom_fwd - xc) * math.cos(th) - (nom_lat - yc) * math.sin(th)
                Y = (nom_fwd - xc) * math.sin(th) + (nom_lat - yc) * math.cos(th)
                if X >= min_fwd - 1e-6:
                    xs.append(X)
                    ys.append(Y)
    if not xs:
        xs, ys = [min_fwd], [0.0]
    angs = sorted(math.degrees(math.atan2(Y, X)) for X, Y in zip(xs, ys))
    return {
        'x_range': (round(min(xs), 3), round(max(xs), 3)),
        'y_range': (round(min(ys), 3), round(max(ys), 3)),
        'yaw_range': (round(angs[0], 1), round(angs[-1], 1)),
        'backup_m': round(backup_m, 3),
    }


# ---------------------------------------------------------------------------
# 层②延伸：离线 FK 规划搜索档位
# ---------------------------------------------------------------------------

def _collect_joints(cfg, keys):
    """读 search.observe_joints_rad.{key...}，缺省回退 located_item 标定角。"""
    obs = _cfg_list(cfg, 'search.observe_joints_rad', None) or {}
    d = {
        'arm_joint1': 0.0, 'arm_joint2': -0.353, 'arm_joint3': 1.414, 'arm_joint4': 1.649,
    }
    for k in keys:
        if isinstance(obs, dict) and k in obs:
            try:
                d[k] = float(obs[k])
            except (TypeError, ValueError):
                pass
    return d


def compute_sweep_plan(cfg: dict, camera_hfov_deg=28.0, plane_z=0.045) -> dict:
    """在 located_item 观察位基准上，用离线 FK 规划 arm_joint1(横向)+arm_joint4(纵向) 搜索档位。

    档位选择原则（决策以视觉为准，档位只求"扫过工作带大概率看到物块"，不需数学拼满）：
      - joint1 横向：物块方向角带 [yaw_lo,yaw_hi]，单档视野 ±hfov → 中心线档位铺到带边缘。
      - joint4 纵向：单看横向档(纵向=观察位)可能漏纵向带边；用 FK 求 joint4 倾角使光轴纵向落点
        覆盖带内远/近，作为补扫纵向档。纵向档 = {0} ∪ {远档, 近档}。

    返回:
      observe: 观察位绝对关节角 dict {arm_joint1..4}
      lateral_sweeps_deg: joint1 相对观察位的横向摆角列表(°)
      tilt_sweeps_deg:    joint4 相对观察位的纵向倾角列表(°)
      backup_m: 后退理论量
      x_range / yaw_range: 工作带（供日志）
    """
    base = compute_search_range(cfg, camera_hfov_deg)
    x_lo, x_hi = base['x_range']
    yaw_lo, yaw_hi = base['yaw_range']

    obs = _collect_joints(cfg, ['arm_joint1', 'arm_joint2', 'arm_joint3', 'arm_joint4'])
    j1_lim = _cfg_list(cfg, 'search.j1_pan_deg', [-37.0, 37.0])
    j4_lim = _cfg_list(cfg, 'search.j4_tilt_deg', [-25.0, 25.0])

    # ---- joint1 横向档：铺中心线到方向角带边缘 ----
    need = max(abs(yaw_lo), abs(yaw_hi))
    lateral = [0.0]
    if need > camera_hfov_deg:
        edge = need - camera_hfov_deg          # 需把中心线摆到的最大角
        lateral = [0.0, edge, -edge]
    lat_clamped = [max(j1_lim[0], min(j1_lim[1], a)) for a in lateral]
    lateral = sorted(set(round(a, 1) for a in lat_clamped)) or [0.0]

    # ---- joint4 纵向档：FK 求 0 档光轴纵向落点；若带边缘未被覆盖，求倾角补扫 ----
    q2, q3 = obs['arm_joint2'], obs['arm_joint3']
    q1_obs, q4_obs = obs['arm_joint1'], obs['arm_joint4']

    def _bx(q4):
        """joint1=观察位, joint4=q4 时光轴纵向落点 x（横向近似为观察位不变）。"""
        p = boresight_on_plane(q1_obs, q2, q3, q4, plane_z)
        return p[0] if p else None

    x0 = _bx(q4_obs)
    tilt = [0.0]
    if x0 is not None:
        lo_bound, hi_bound = j4_lim[0], j4_lim[1]
        # 远端 x_hi：需落点 ≥ x_hi → 找最小 q4 使 _bx≥x_hi（q4 增大通常看更远，试探方向取绝对）
        def _scan_bound(goal_x, lo, hi):
            best = None
            for g in np.linspace(lo, hi, 31):
                q4g = q4_obs + math.radians(g)
                bx = _bx(q4g)
                if bx is not None and abs(bx - goal_x) < 0.03:
                    best = g
            return best
        # 只加能显著移动落点的档（0.03m 分辨率粗糙但足够覆盖判断）
        far = _scan_bound(x_hi, 0, hi_bound)
        near = _scan_bound(x_lo, lo_bound, 0)
        for g in (far, near):
            if g is not None and g not in tilt:
                tilt.append(round(g, 1))
    tilt = sorted(tilt)

    return {
        'observe': {k: round(v, 4) for k, v in obs.items()},
        'lateral_sweeps_deg': lateral,
        'tilt_sweeps_deg': tilt,
        'backup_m': base['backup_m'],
        'x_range': base['x_range'],
        'yaw_range': base['yaw_range'],
        'boresight0_x': round(x0, 3) if x0 is not None else None,
    }
