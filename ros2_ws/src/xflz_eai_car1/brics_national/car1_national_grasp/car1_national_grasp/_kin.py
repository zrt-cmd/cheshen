"""brics 侧 IK 解算封装：调用 arm/kinematics 的 solve_analytical_ik + angle2pulse。

供 ArmSkill.ik_grasp 使用（路线 B：不用 arm_controller 的 auto-pitch，自己解算再转 PWM）。
"""
import sys
import os
from pathlib import Path

_KIN_PATH = Path('/home/iflytek/ros2_ws/src/xflz_eai_car1/arm/kinematics/kinematics')
if str(_KIN_PATH) not in sys.path:
    sys.path.insert(0, str(_KIN_PATH))

from config import Point3D  # noqa: E402
from ik_analytical import solve_analytical_ik  # noqa: E402
from transform import angle2pulse  # noqa: E402


def solve_ik(x, y, z, pitch=3.14159):
    """IK 解算 (x,y,z)+pitch → 关节角 q1..q5（list）。无可行解返回 None。"""
    try:
        sol = solve_analytical_ik(Point3D(x, y, z), target_pitch_rad=pitch)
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