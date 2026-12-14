"""brics 侧 IK 解算封装：调用 arm/kinematics 的 solve_analytical_ik + angle2pulse。

供 ArmSkill.ik_grasp 使用（路线 B：不用 arm_controller 的 auto-pitch，自己解算再转 PWM）。
"""
import sys
import math

import numpy as np
from pathlib import Path

_KIN_PATH = Path('/home/iflytek/ros2_ws/src/xflz_eai_car1/arm/kinematics/kinematics')
if str(_KIN_PATH) not in sys.path:
    sys.path.insert(0, str(_KIN_PATH))

from config import Point3D  # noqa: E402
from ik_analytical import solve_analytical_ik  # noqa: E402
from transform import angle2pulse  # noqa: E402
from fk import compute_fk  # noqa: E402


# The robot's fixed base_footprint -> base_link transform is (0, 0, 0.029).
_BASE_LINK_HEIGHT_M = 0.029


def solve_ik(x, y, z, pitch=3.14159):
    """Solve a base_link target with the vendor solver in base_footprint."""
    try:
        sol = solve_analytical_ik(Point3D(x, y, z + _BASE_LINK_HEIGHT_M), target_pitch_rad=pitch)
    except Exception:
        return None
    if sol is None:
        return None
    # 求解器在无解/超可达/超关节限位时返回带 error 的 IKSolution（q2..q5 会被置 0），
    # 必须视为无解返回 None，否则会把垃圾解当可用（臂会摆到错误位姿）。
    err = getattr(sol, 'error', None)
    if err:
        return None
    # sol 可能是 namedtuple/对象，含 q1..q5
    try:
        q = [sol.q1, sol.q2, sol.q3, sol.q4, sol.q5]
    except AttributeError:
        # 若是 dict
        q = [sol['q1'], sol['q2'], sol['q3'], sol['q4'], sol['q5']]
    return q


def angle_to_pwm(q):
    """关节角(rad 列表) → [[servo_id, pwm], ...]"""
    return angle2pulse(list(q))
def grasp_wrist_angle(q, top_edge_yaw, alternate=False):
    """Align the jaw opening axis with one of the measured cube edges."""
    names = (f'arm_joint{i}' for i in range(1, 6))
    _, tool = compute_fk(dict(zip(names, [*q[:4], 0.0])))
    # The jaws separate along arm_link6 Y, which is approximately -tool Y.
    # Undo the pitched tool's projection into base XY before setting joint 5.
    tool_xy = tool[:2, :2]
    if abs(np.linalg.det(tool_xy)) < .3:
        return None
    angles = []
    for yaw in (top_edge_yaw, top_edge_yaw + math.pi / 2):
        x, y = np.linalg.solve(tool_xy, [math.cos(yaw), math.sin(yaw)])
        angles.append(math.remainder(math.atan2(-x, y), math.pi))
    angles.sort(key=abs)
    return angles[int(alternate)]
