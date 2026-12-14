#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
真机数字孪生同步调试中继节点 twin_bridge_node

单进程 = rclpy Node + Flask + SocketIO（复用 test/camera_web_viewer/server.py 模式）。
- 订阅真机 /tf /tf_static /joint_states /arm_controller/target_pose
- 用 car1_kinematics 的 FK 算「实际 TCP」，lookup 关键 TF 坐标系（camera）
- 15Hz socketio.emit('twin_state') 推浏览器孪生（关节角/底盘位姿/坐标系/目标/实际TCP）
- 接收前端事件：
    'ik_request'  {x,y,z,pitch|null} → 真机 IK → emit 'ik_result'（关节角+IK后TCP）供孪生模拟
    'apply_joints'{joints, t0}      → 发 /arm_controller/joint_command 执行真机（阶段5）
    'set_target'  {x,y,z,pitch}     → 更新孪生目标 marker（不触发 IK）

可选：
  --no-camera  不订阅相机 RGB/depth（阶段3 之前可关）
  --detect     启用方块检测（复用 OpenCVColorLocator，阶段3）

用法：
  source /opt/ros/humble/setup.bash && source ~/ros2_ws/install/setup.bash
  python3 twin_bridge_node.py --port 8001
  浏览器: http://<板子IP>:8001/
"""
import argparse
import math
import os
import sys
import threading
import time

# ---------------------------------------------------------------------------
# 确保 car1_kinematics 可导入（colcon install 后直接可用；兜底加源码路径）
# ---------------------------------------------------------------------------
def _ensure_kinematics():
    try:
        from kinematics.config import Point3D  # noqa: F401
        return
    except ImportError:
        pass
    here = os.path.dirname(os.path.abspath(__file__))
    kin = os.path.abspath(os.path.join(here, '..', '..', '..', 'arm', 'kinematics'))
    if os.path.isdir(kin) and kin not in sys.path:
        sys.path.insert(0, kin)

_ensure_kinematics()
from kinematics.config import Point3D          # noqa: E402
from kinematics.fk import compute_fk            # noqa: E402
from kinematics.ik_analytical import (          # noqa: E402
    solve_analytical_ik, solve_analytical_ik_auto_pitch, solution_to_dict,
)

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped
from tf2_ros import Buffer, TransformListener

ARM_JOINTS = ['arm_joint1', 'arm_joint2', 'arm_joint3', 'arm_joint4', 'arm_joint5']


def rot_to_quat(R):
    """3x3 旋转矩阵 → (qx,qy,qz,qw)，Shepperd 法防奇点。"""
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2.0
        qw = 0.25 * s
        qx = (R[2, 1] - R[1, 2]) / s
        qy = (R[0, 2] - R[2, 0]) / s
        qz = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
        qw = (R[2, 1] - R[1, 2]) / s
        qx = 0.25 * s
        qy = (R[0, 1] + R[1, 0]) / s
        qz = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
        qw = (R[0, 2] - R[2, 0]) / s
        qx = (R[0, 1] + R[1, 0]) / s
        qy = 0.25 * s
        qz = (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
        qw = (R[1, 0] - R[0, 1]) / s
        qx = (R[0, 2] + R[2, 0]) / s
        qy = (R[1, 2] + R[2, 1]) / s
        qz = 0.25 * s
    return (round(qx, 6), round(qy, 6), round(qz, 6), round(qw, 6))


def quat_pitch(qx, qy, qz, qw):
    """四元数 → 末端 pitch（约 2*atan2(qy,qw)，与 arm_controller 提取一致）。"""
    return 2.0 * math.atan2(qy, qw)


class TwinBridgeNode(Node):
    def __init__(self, socketio, args):
        super().__init__('twin_bridge_node')
        self.socketio = socketio
        self.args = args

        # ---- 数据存储（ROS 回调线程写，stream_loop 读） ----
        self.latest_joints = {}        # {name: rad}
        self.latest_target = None      # {x,y,z,pitch}
        self.latest_detect = None      # 阶段3
        self.latest_rgb = None
        self.latest_depth = None       # 深度彩色图 base64
        self.latest_depth_raw = None   # 原始深度（米，float32 ndarray）——点读用
        self.latest_cam_info = None    # RGB 内参 {fx,cx,cy}
        self.latest_depth_info = None  # depth 内参 {fx,fy,cx,cy}
        self.last_query = None         # 最近一次 query_point 结果
        self.joint_cmd = None          # 阶段5 指令关节（下发目标）
        self._lock = threading.Lock()

        # ---- TF ----
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # ---- 订阅 ----
        self.joint_sub = self.create_subscription(
            JointState, '/joint_states', self._on_joint_state, 10)
        self.target_sub = self.create_subscription(
            PoseStamped, '/arm_controller/target_pose', self._on_target, 10)

        self.bridge = None
        self.locator = None
        if not args.no_camera:
            self._init_camera()
        if args.detect:
            self._init_detector()

        # ---- 发布（阶段5 下发执行） ----
        from sensor_msgs.msg import JointState as _JS
        self.joint_cmd_pub = self.create_publisher(_JS, '/arm_controller/joint_command', 10)

        # ---- 主动查询真实关节位姿（启动时一次） ----
        # /joint_states 默认读缓存（指令值），若机械臂从未被下过指令则缓存=init(1500)→模型全 0 位。
        # 启动后调一次 refresh_positions 让 servo_controller 串口读回真实位姿，缓存刷新→模型跟上实物。
        from std_srvs.srv import Trigger as _Trigger
        self.refresh_client = self.create_client(
            _Trigger, '/servo_controller/refresh_positions')
        self._refresh_timer = self.create_timer(2.0, self._startup_refresh)

        self.get_logger().info('twin_bridge_node 启动')
        self.get_logger().info(
            f'camera={"on" if not args.no_camera else "off"} detect={"on" if args.detect else "off"}')

    def _startup_refresh(self):
        """启动后主动查询一次真实关节位姿（仅一次）。"""
        self._refresh_timer.cancel()
        self._call_refresh(source='startup')

    def on_refresh(self, data):
        """前端触发（界面刷新/连接）：强制读回一次真实关节位姿。"""
        self._call_refresh(source='ui')

    def _call_refresh(self, source):
        if not self.refresh_client.service_is_ready():
            self.get_logger().warn(f'[{source}] refresh_positions 服务未就绪，跳过')
            if source == 'ui':
                self.socketio.emit('refresh_result', {'ok': False, 'error': '服务未就绪'})
            return
        req = self.refresh_client.srv_type.Request()
        future = self.refresh_client.call_async(req)
        future.add_done_callback(lambda f: self._refresh_done(f, source))

    def _refresh_done(self, future, source):
        try:
            resp = future.result()
            self.get_logger().info(
                f'[{source}] 查询真实关节位姿: success={resp.success} {resp.message}')
            if source == 'ui':
                self.socketio.emit('refresh_result', {
                    'ok': resp.success, 'message': resp.message})
        except Exception as e:
            self.get_logger().warn(f'[{source}] 查询失败: {e}')
            if source == 'ui':
                self.socketio.emit('refresh_result', {'ok': False, 'error': repr(e)})

    # ------------------------------------------------------------------
    # 回调
    # ------------------------------------------------------------------
    def _on_joint_state(self, msg):
        joints = {n: float(p) for n, p in zip(msg.name, msg.position)}
        with self._lock:
            self.latest_joints = joints

    def _on_target(self, msg):
        p = msg.pose.position
        q = msg.pose.orientation
        pitch = quat_pitch(q.x, q.y, q.z, q.w)
        with self._lock:
            self.latest_target = {'x': p.x, 'y': p.y, 'z': p.z, 'pitch': pitch}

    # ------------------------------------------------------------------
    # 相机 / 检测（阶段3）
    # ------------------------------------------------------------------
    def _init_camera(self):
        from cv_bridge import CvBridge
        self.bridge = CvBridge()
        try:
            import cv2  # noqa
        except ImportError:
            self.get_logger().warn('cv2 不可用，相机功能关闭')
            self.args.no_camera = True
            return
        self.rgb_sub = self.create_subscription(
            self._img_type(), '/ascamera_hp60c/camera_publisher/rgb0/image',
            self._on_rgb, qos_profile_sensor_data)
        self.depth_sub = self.create_subscription(
            self._img_type(), '/ascamera_hp60c/camera_publisher/depth0/image_raw',
            self._on_depth, qos_profile_sensor_data)
        # 相机内参（点读反投影用真值；ascamera camera_info 为 RELIABLE，用默认 QoS）
        try:
            from sensor_msgs.msg import CameraInfo
            self.info_sub = self.create_subscription(
                CameraInfo, '/ascamera_hp60c/camera_publisher/rgb0/camera_info',
                self._on_rgb_info, 5)
            self.dinfo_sub = self.create_subscription(
                CameraInfo, '/ascamera_hp60c/camera_publisher/depth0/camera_info',
                self._on_depth_info, 5)
        except Exception as e:
            self.get_logger().warn(f'camera_info 订阅失败（点读将用默认内参）: {e}')

    def _img_type(self):
        from sensor_msgs.msg import Image
        return Image

    def _on_rgb(self, msg):
        try:
            import cv2
            img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            ok, buf = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 70])
            if ok:
                import base64
                with self._lock:
                    self.latest_rgb = base64.b64encode(buf).decode()
        except Exception as e:
            self.get_logger().error(f'rgb: {e}')

    def _on_depth(self, msg):
        try:
            import cv2
            import numpy as np
            d16 = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
            dm = d16.astype(np.float32) / 1000.0
            norm = np.clip(dm, 0, 5.0) / 5.0
            color = cv2.applyColorMap((norm * 255).astype(np.uint8), cv2.COLORMAP_TURBO)
            ok, buf = cv2.imencode('.jpg', color, [cv2.IMWRITE_JPEG_QUALITY, 70])
            if ok:
                import base64
                with self._lock:
                    self.latest_depth = base64.b64encode(buf).decode()
                    self.latest_depth_raw = dm   # 原始米制数组（点读用）
        except Exception as e:
            self.get_logger().error(f'depth: {e}')

    def _on_rgb_info(self, msg):
        k = list(msg.k)
        if len(k) >= 9 and k[0] > 0:
            with self._lock:
                self.latest_cam_info = {'fx': float(k[0]), 'fy': float(k[4]),
                                        'cx': float(k[2]), 'cy': float(k[5])}

    def _on_depth_info(self, msg):
        k = list(msg.k)
        if len(k) >= 9 and k[0] > 0:
            with self._lock:
                self.latest_depth_info = {'fx': float(k[0]), 'fy': float(k[4]),
                                          'cx': float(k[2]), 'cy': float(k[5])}

    def _init_detector(self):
        try:
            sys.path.insert(0, os.path.abspath(os.path.join(
                os.path.dirname(__file__), '..', '..', '..', 'brics', 'car1_brics_task')))
            from car1_brics_task.skills.cube_skill import OpenCVColorLocator
            self.locator = OpenCVColorLocator(self)
            self.get_logger().info('方块检测已启用 (OpenCVColorLocator)')
        except Exception as e:
            self.get_logger().warn(f'检测初始化失败，已跳过: {e}')

    def _run_detect_loop(self):
        while rclpy.ok():
            if self.locator is not None:
                try:
                    d = self.locator.detect()
                    with self._lock:
                        self.latest_detect = d
                except Exception as e:
                    self.get_logger().error(f'detect: {e}')
            time.sleep(0.5)  # 2Hz

    # ------------------------------------------------------------------
    # FK：真实关节角 → 实际 TCP（base_footprint 系）
    # ------------------------------------------------------------------
    def _fk_actual(self):
        with self._lock:
            joints = dict(self.latest_joints)
        q = {j: joints[j] for j in ARM_JOINTS if j in joints}
        if len(q) < len(ARM_JOINTS):
            return None
        try:
            pos, mat = compute_fk(q)
            qx, qy, qz, qw = rot_to_quat(mat[:3, :3])
            return {'x': round(pos.x, 4), 'y': round(pos.y, 4), 'z': round(pos.z, 4),
                    'qx': qx, 'qy': qy, 'qz': qz, 'qw': qw,
                    'pitch': round(quat_pitch(qx, qy, qz, qw), 3)}
        except Exception as e:
            self.get_logger().error(f'fk: {e}')
            return None

    # ------------------------------------------------------------------
    # 关键 TF 坐标系
    # ------------------------------------------------------------------
    def _tf_pose(self, target, source, now=None):
        """返回 source 帧原点在 target 帧系下的 {x,y,z,qx,qy,qz,qw}。"""
        try:
            t = self.tf_buffer.lookup_transform(target, source, rclpy.time.Time())
            tr = t.transform.translation
            q = t.transform.rotation
            return {'x': round(tr.x, 4), 'y': round(tr.y, 4), 'z': round(tr.z, 4),
                    'qx': q.x, 'qy': q.y, 'qz': q.z, 'qw': q.w}
        except Exception:
            return None

    def _base_pose(self):
        """odom → base_footprint（底盘在里程计系下的位姿）。"""
        return self._tf_pose('odom', 'base_footprint')

    def _camera_pose(self):
        """base_footprint → camera_depth_optical_frame（相机坐标系在孪生场景系下）。"""
        return self._tf_pose('base_footprint', 'camera_depth_optical_frame')

    # ------------------------------------------------------------------
    # Socket 事件
    # ------------------------------------------------------------------
    def on_query_point(self, data):
        """前端点击相机画面像素 → 真机读深度 + 反投影 + TF → 返回相机系/base系 3D 点。

        全部在真机算：RGB 像素 →（RGB→depth 内参映射）→ depth 深度 → 相机光学系 3D
        → TF(camera_depth_optical_frame→base_footprint) → base 系 3D 点。
        """
        try:
            px = float(data.get('x')); py = float(data.get('y'))
        except Exception:
            self.socketio.emit('query_point_result', {'ok': False, 'error': '像素格式错误'})
            return
        try:
            import numpy as np
            import math
            from geometry_msgs.msg import PointStamped
            from tf2_geometry_msgs import do_transform_point
            with self._lock:
                d = self.latest_depth_raw
                ci = dict(self.latest_cam_info) if self.latest_cam_info else None
                di = dict(self.latest_depth_info) if self.latest_depth_info else None
            if d is None:
                self.socketio.emit('query_point_result', {'ok': False, 'error': '深度未就绪'})
                return
            h, w = d.shape[:2]
            if not (0 <= int(px) < w and 0 <= int(py) < h):
                self.socketio.emit('query_point_result', {'ok': False, 'error': '像素越界'})
                return
            # RGB 内参（检测/点击在 RGB 图上）
            fxr = ci['fx'] if ci else 370.0
            fyr = ci['fy'] if ci else 370.0
            cxr = ci['cx'] if ci else w / 2.0
            cyr = ci['cy'] if ci else h / 2.0
            # depth 内参（读深度用）
            fxd = di['fx'] if di else fxr
            fyd = di['fy'] if di else fyr
            cxd = di['cx'] if di else cxr
            cyd = di['cy'] if di else cyr
            # RGB→depth 像素映射：同一射线方向（RGB/depth 内参不同，未像素对齐）
            pdx = fxd * (px - cxr) / fxr + cxd
            pdy = fyd * (py - cyr) / fyr + cyd
            z = self._read_depth_m(d, pdx, pdy, w, h)
            if z is None or z <= 0.05 or math.isnan(z) or z > 5.0:
                self.socketio.emit('query_point_result', {'ok': False, 'error': f'深度无效({z})'})
                return
            # 相机光学系 3D：x 右、y 下、z 前
            dx = (px - cxr) / fxr * z
            dy = (py - cyr) / fyr * z
            # TF → base_footprint
            cam_pt = PointStamped()
            cam_pt.header.frame_id = 'camera_depth_optical_frame'
            cam_pt.point.x = float(dx); cam_pt.point.y = float(dy); cam_pt.point.z = float(z)
            tf = self.tf_buffer.lookup_transform(
                'base_footprint', 'camera_depth_optical_frame',
                rclpy.time.Time(), timeout=rclpy.duration.Duration(seconds=0.3))
            base = do_transform_point(cam_pt, tf)
            result = {
                'ok': True,
                'px': int(px), 'py': int(py),
                'depth_m': round(z, 3),
                'cam': {'x': round(dx, 4), 'y': round(dy, 4), 'z': round(z, 4)},
                'base': {'x': round(base.point.x, 4), 'y': round(base.point.y, 4),
                         'z': round(base.point.z, 4)},
            }
            with self._lock:
                self.last_query = result
            self.get_logger().info('query_point: px=%s py=%s depth=%.3f base=(%.3f,%.3f,%.3f)' % (
                result['px'], result['py'], z, base.point.x, base.point.y, base.point.z))
            self.socketio.emit('query_point_result', result)
        except Exception as e:
            self.get_logger().error(f'query_point: {e}')
            self.socketio.emit('query_point_result', {'ok': False, 'error': repr(e)})

    @staticmethod
    def _read_depth_m(d, px, py, w, h):
        """读 depth 米制值；无效则取 3x3 邻域中位数（RGB→depth 像素是浮点）。"""
        import numpy as np
        xi = int(round(px)); yi = int(round(py))
        if 0 <= xi < w and 0 <= yi < h:
            v = float(d[yi, xi])
            if 0.05 < v < 5.0:
                return v
        # 邻域中位数（box 3x3，越界裁切）
        x0, x1 = max(xi - 1, 0), min(xi + 2, w)
        y0, y1 = max(yi - 1, 0), min(yi + 2, h)
        reg = d[y0:y1, x0:x1]
        ok = reg[(reg > 0.05) & (reg < 5.0)]
        if ok.size == 0:
            return None
        return float(np.median(ok))

    def on_ik_request(self, data):
        """前端设定目标 TCP → 真机 IK → 回推关节角 + IK 后 TCP。"""
        try:
            x = float(data.get('x')); y = float(data.get('y')); z = float(data.get('z'))
            self.get_logger().info('ik_request: x=%s y=%s z=%s pitch=%s' % (
                x, y, z, data.get('pitch')))
            pitch = data.get('pitch')
            pitch = float(pitch) if pitch not in (None, '') else None
            # 前端 UI 用"度"（0=竖直向上,180=向下抓取），Python IK 接收弧度 → 转 rad
            # （和 car1_web_server 前端一致：pitchRad = pitchDeg * π/180）
            if pitch is not None:
                pitch = pitch * math.pi / 180.0
            target = Point3D(x=x, y=y, z=z)
            if pitch is None:
                sol = solve_analytical_ik_auto_pitch(target, preferred_pitch_rad=0.0)
            else:
                sol = solve_analytical_ik(target, target_pitch_rad=pitch)
            if sol.error:
                self.socketio.emit('ik_result', {'ok': False, 'error': str(sol.error)})
                return
            angles = solution_to_dict(sol)
            joints = [round(angles[j], 4) for j in ARM_JOINTS]
            # IK 后 TCP（FK 验证）
            pos, mat = compute_fk(angles)
            qx, qy, qz, qw = rot_to_quat(mat[:3, :3])
            self.socketio.emit('ik_result', {
                'ok': True,
                'joints': joints,
                'tcp': {'x': round(pos.x, 4), 'y': round(pos.y, 4), 'z': round(pos.z, 4),
                        'qx': qx, 'qy': qy, 'qz': qz, 'qw': qw,
                        'pitch': round(quat_pitch(qx, qy, qz, qw), 3)},
                'branch': sol.branch,
                'autoPitch': bool(sol.autoPitch),
            })
        except Exception as e:
            self.socketio.emit('ik_result', {'ok': False, 'error': repr(e)})

    def on_apply_joints(self, data):
        """把关节角下发真机执行（阶段5）。data={joints:[5个弧度], duration:秒}。"""
        try:
            joints = [float(v) for v in data.get('joints', [])]
            if len(joints) != 5:
                self.socketio.emit('apply_result', {'ok': False, 'error': '需 5 个关节角'})
                return
            msg = JointState()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.name = list(ARM_JOINTS)
            msg.position = joints
            duration = float(data.get('duration', 2.0))
            msg.effort = [duration]  # arm_controller 从 effort[0] 取时长
            self.joint_cmd_pub.publish(msg)
            with self._lock:
                self.joint_cmd = dict(zip(ARM_JOINTS, joints))
            self.socketio.emit('apply_result', {'ok': True})
        except Exception as e:
            self.socketio.emit('apply_result', {'ok': False, 'error': repr(e)})

    def on_set_target(self, data):
        try:
            with self._lock:
                self.latest_target = {
                    'x': float(data['x']), 'y': float(data['y']), 'z': float(data['z']),
                    'pitch': float(data['pitch']) if data.get('pitch') not in (None, '') else None}
        except Exception as e:
            self.get_logger().error(f'set_target: {e}')

    # ------------------------------------------------------------------
    # 推送
    # ------------------------------------------------------------------
    def stream_loop(self):
        while True:
            try:
                payload = {'ts': time.time()}
                with self._lock:
                    payload['joints'] = dict(self.latest_joints)
                    payload['target'] = dict(self.latest_target) if self.latest_target else None
                    payload['detect'] = dict(self.latest_detect) if self.latest_detect else None
                    payload['joint_cmd'] = dict(self.joint_cmd) if self.joint_cmd else None
                    payload['rgb'] = self.latest_rgb
                    payload['depth'] = self.latest_depth
                    payload['query'] = dict(self.last_query) if self.last_query else None
                payload['tcp_actual'] = self._fk_actual()
                payload['base_pose'] = self._base_pose()
                payload['camera_pose'] = self._camera_pose()
                if getattr(self, '_dbg_n', 0) >= 15:
                    self.get_logger().info(
                        'tcp_actual=%s camera=%s base=%s' % (
                            payload.get('tcp_actual'), payload.get('camera_pose'),
                            payload.get('base_pose')))
                    self._dbg_n = 0
                self._dbg_n = getattr(self, '_dbg_n', 0) + 1
                self.socketio.emit('twin_state', payload)
                self.socketio.sleep(1.0 / 15.0)
            except Exception:
                self.socketio.sleep(0.2)


# ---------------------------------------------------------------------------
# Flask + SocketIO 服务
# ---------------------------------------------------------------------------
def main(args=None):
    ap = argparse.ArgumentParser(description='真机数字孪生调试中继')
    ap.add_argument('--port', type=int, default=8001)
    ap.add_argument('--no-camera', action='store_true',
                    default=os.environ.get('TWIN_NO_CAMERA') == '1',
                    help='不订阅相机 RGB/depth')
    ap.add_argument('--detect', action='store_true',
                    default=os.environ.get('TWIN_DETECT') == '1',
                    help='启用方块检测')
    cli = ap.parse_args(args)

    from flask import Flask, send_from_directory
    from flask_socketio import SocketIO

    here = os.path.dirname(os.path.abspath(__file__))
    STATIC = os.path.join(here, 'static')
    flask_app = Flask(__name__, static_folder=None)
    socketio = SocketIO(flask_app, cors_allowed_origins='*', async_mode='threading')

    @flask_app.route('/')
    def index():
        return send_from_directory(STATIC, 'index.html')

    @flask_app.route('/<path:path>')
    def static_files(path):
        return send_from_directory(STATIC, path)

    rclpy.init(args=None)
    node = TwinBridgeNode(socketio, cli)

    @socketio.on('ik_request')
    def _ik(data):
        node.on_ik_request(data or {})

    @socketio.on('apply_joints')
    def _apply(data):
        node.on_apply_joints(data or {})

    @socketio.on('set_target')
    def _set_target(data):
        node.on_set_target(data or {})

    @socketio.on('refresh')
    def _refresh(data):
        node.on_refresh(data or {})

    @socketio.on('query_point')
    def _query(data):
        node.on_query_point(data or {})

    def ros_spin():
        rclpy.spin(node)

    threading.Thread(target=ros_spin, daemon=True).start()
    if cli.detect:
        threading.Thread(target=node._run_detect_loop, daemon=True).start()
    socketio.start_background_task(node.stream_loop)

    node.get_logger().info(f'Web server: http://0.0.0.0:{cli.port}/  (LAN 可访问)')
    try:
        socketio.run(flask_app, host='0.0.0.0', port=cli.port,
                     allow_unsafe_werkzeug=True)
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()
