"""几何小工具：yaw<->四元数、角度归一化。"""
import math

from geometry_msgs.msg import Quaternion


def yaw_to_quat(yaw: float) -> Quaternion:
    q = Quaternion()
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)
    return q


def wrap_pi(angle: float) -> float:
    """归一到 (-pi, pi]"""
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle <= -math.pi:
        angle += 2.0 * math.pi
    return angle


def quat_to_yaw(q) -> float:
    """四元数 -> yaw（Z 旋转）"""
    return wrap_pi(math.atan2(2.0 * (q.w * q.z), 1.0 - 2.0 * (q.z * q.z)))
