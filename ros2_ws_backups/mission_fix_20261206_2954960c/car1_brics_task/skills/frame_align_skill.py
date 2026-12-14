"""仓库白色线框对齐（frame_align）——投放前视觉挪车，把白框中心对到画面中心。

复用 OpenCVColorLocator（白框检测 + TF 反投影到 base_link），计算白框中心相对
画面中心（相机光心）的横向/纵深偏差，发 /cmd_vel 车体平移，使白框中心对齐。

目标：白框中心在画面中心（即 base_link 正前方），容差 < 3cm。
"""
import math

from .base_skill import SkillResult
from .cube_skill import OpenCVColorLocator


class FrameAlignSkill:
    """仓库白框对齐。detect+guide = 闭环 tick 驱动（同 CubeLocateSkill 风格）。

    backend 复用 opencv 白框定位；本类只负责「中心偏差 → 挪车命令」。
    """

    def __init__(self, node, backend='opencv',
                 cmd_vel_topic='/cmd_vel',
                 target_cx=0.0, tol=0.03,
                 linear_speed=0.08, angular_speed=0.6,
                 **loc_kwargs):
        self._node = node
        self._backend = backend
        self._target_cx = target_cx          # 目标横向偏置（0 = 白框中心对到画面中心）
        self._tol = tol                      # 容差 <3cm
        self._linear_speed = linear_speed
        self._angular_speed = angular_speed
        self._loc = None
        if backend == 'opencv':
            self._loc = OpenCVColorLocator(node, **loc_kwargs)
        try:
            from geometry_msgs.msg import Twist
            self._Twist = Twist
        except Exception as e:
            self._node.get_logger().warn(f'Twist 消息导入失败: {e}')
            self._Twist = None
        self._cmd_pub = None

    def align_once(self) -> SkillResult:
        """检测一次白框并返回定位（可能 None=未检出）。ok.data = {x, z} base 系。"""
        if self._backend != 'opencv' or self._loc is None:
            return SkillResult.fail(f'frame_align backend {self._backend} 未支持')
        det = self._loc.detect(use_camera_frame=True)
        if det is None:
            return SkillResult.fail('no white frame detected (opencv)')
        return SkillResult.ok(data={
            'x': det.get('lateral', det.get('x', 0.0)),
            'z': det.get('forward', det.get('z', 0.0)),
        })

    def guide_cmd(self, det: dict):
        """根据白框中心 base 系横向偏差返回一次挪车 Twist；已到位返回 None。

        det.x = 白框中心在 base_link 的横向偏差（x 左右，正为左、负为右）。
        目标：让 det.x 趋于 target_cx（0），横向居中；纵深归中容差内不反复前推。
        """
        if self._Twist is None or det is None:
            return None
        x = det.get('x', 0.0)
        z = det.get('z', 0.0)
        err = x - self._target_cx
        if abs(err) <= self._tol:
            return None
        cmd = self._Twist()
        cmd.linear.x = 0.0
        cmd.linear.y = -self._linear_speed if err > 0 else self._linear_speed
        cmd.angular.z = 0.0
        self._node.get_logger().info(
            f'[frame_align][guide] x={x:.3f} err={err:.3f} tol={self._tol:.3f} '
            f'cmd(vy={cmd.linear.y:.3f})')
        return cmd

    def publish_cmd(self, cmd):
        if cmd is None:
            return
        if self._cmd_pub is None:
            self._cmd_pub = self._node.create_publisher(self._Twist, '/cmd_vel', 10)
        self._cmd_pub.publish(cmd)
