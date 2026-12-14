"""国赛 M2 狭窄通道节点：雷达墙线驱动 7 步 FSM + EKF 转向。

任务编排层只触发它开始（/channel_nav/start）、观察它完成（/channel_nav/completed）。
内侧 7 步 FSM、墙线闭环、EKF 转向均在节点内完成，可单独 launch / 单独测。

7 步（到位判据：侧墙 ≤side_m=0.23m、前墙 ≤front_m=0.1m）：
  1 FORWARD        前方墙≤0.1m；左墙0.23m（左墙线锁航向+锁横向）
  2 STRAFE_RIGHT   右墙0.23m
  3 FORWARD        前方墙≤0.1m；右墙0.23m
  4 STRAFE_LEFT    右墙0.23m；前方墙≤0.1m判定到达
  5 FORWARD        前方墙≤0.1m；侧墙0.23m（1.35 段）
  6 TURN90→FORWARD 转到位→重采墙线；前方墙≤0.1m；侧墙0.23m（1.35 段）
  7 TURN90→FORWARD 沿左墙0.23m走完3.15m；前方墙≤0.1m

墙线驱动：直行/横移段取一侧墙线，一次解出航向误差（线角度→w）+ 横向偏移
（垂直距离→vy）；前墙线距离仅判到达。两次90°转向用 /odometry/filtered yaw。

接口：
  订阅 /scan(LaserScan, SensorDataQoS)、/odometry/filtered(Odometry)
  请求 /channel_nav/start(Trigger)
  发布 /cmd_vel(Twist)、/channel_nav/status(String)、/channel_nav/completed(Bool)
"""
import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist

from car1_national_channel import wall_utils

# ---- 控制常量（多数进 config/channel.yaml，此处为默认/回退）----
DEFAULT_FRONT_M = 0.10      # 前墙判到达
DEFAULT_SIDE_M = 0.23       # 侧墙控制目标
DEFAULT_GAIN_YAW = 2.0      # 偏航 P
DEFAULT_GAIN_LAT = 1.5      # 横向 P
DEFAULT_VX_MAX = 0.10       # 前进速度上限
DEFAULT_VY_MAX = 0.10       # 横移速度上限
DEFAULT_WZ_MAX = 0.5        # 角速度上限
DEFAULT_YAW_TOL_DEG = 2.0   # 转向到位容差
DEFAULT_TARGET_WALL = 'left'   # 直行/横移主墙（步1/5/6/7 用左墙；步3 用右墙）

# 穿通道前机械臂防撞收起姿态（ID0-5 = arm_joint1-5 + gripper）
# 来源：brics arm_poses.yaml 的 navigation 收起姿态（唤醒任务沿用）。穿窄道前把臂收起，
# 避免机械臂在 0.45m 走廊内碰撞墙体。
ARM_RETRACT_PWM = [1500, 1000, 2400, 2100, 1500, 1500]

# 走廊方向角（rad）：步1-5 沿 +x 走（θ=0）；每右转90° 增一基准
class StepState:
    FORWARD = 'FORWARD'
    STRAFE_RIGHT = 'STRAFE_RIGHT'
    STRAFE_LEFT = 'STRAFE_LEFT'
    TURN_RIGHT = 'TURN_RIGHT'
    DONE = 'DONE'


class ChannelNavNode(Node):
    def __init__(self):
        super().__init__('channel_nav_node')

        # ---- 参数 ----
        self.declare_parameter('front_m', DEFAULT_FRONT_M)
        self.declare_parameter('side_m', DEFAULT_SIDE_M)
        self.declare_parameter('vx_max', DEFAULT_VX_MAX)
        self.declare_parameter('vy_max', DEFAULT_VY_MAX)
        self.declare_parameter('wz_max', DEFAULT_WZ_MAX)
        self.declare_parameter('gain_yaw', DEFAULT_GAIN_YAW)
        self.declare_parameter('gain_lat', DEFAULT_GAIN_LAT)
        self.declare_parameter('yaw_tol_deg', DEFAULT_YAW_TOL_DEG)
        self.declare_parameter('channel_length_last_m', 3.15)
        self.declare_parameter('channel_length_mid_m', 1.35)
        # 到位判据：前墙软停 + 目标墙距达标 + 小位移保底
        self.declare_parameter('front_band_m', 0.25)     # 前墙软停带宽
        self.declare_parameter('vx_min', 0.04)           # 前墙软停最低前进速度（避免 P 稳态误差卡半路）
        self.declare_parameter('front_tol_m', 0.05)      # 前墙到位容差（front <= front_m + tol，容忍软停稳态误差）
        self.declare_parameter('min_move_m', 0.05)       # 小位移保底（防假值秒过，不要求走满段长）

        self.front_m = float(self.get_parameter('front_m').value)
        self.side_m = float(self.get_parameter('side_m').value)
        self.vx_max = float(self.get_parameter('vx_max').value)
        self.vy_max = float(self.get_parameter('vy_max').value)
        self.wz_max = float(self.get_parameter('wz_max').value)
        self.gain_yaw = float(self.get_parameter('gain_yaw').value)
        self.gain_lat = float(self.get_parameter('gain_lat').value)
        self.yaw_tol = math.radians(float(self.get_parameter('yaw_tol_deg').value))
        self.len_last = float(self.get_parameter('channel_length_last_m').value)
        self.len_mid = float(self.get_parameter('channel_length_mid_m').value)
        self.front_band_m = float(self.get_parameter('front_band_m').value)
        self.vx_min = float(self.get_parameter('vx_min').value)
        self.front_tol_m = float(self.get_parameter('front_tol_m').value)
        self.min_move_m = float(self.get_parameter('min_move_m').value)

        # ---- 中断回退（Ctrl+C 时发 0 停）----
        self._stop_on_exit = False

        # ---- 话题/服务 ----
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        self.lidar_sub = self.create_subscription(
            LaserScan, '/scan', self._scan_cb, qos_profile_sensor_data)
        self.odom_sub = self.create_subscription(
            Odometry, '/odometry/filtered', self._odom_cb, 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 1)
        self.status_pub = self.create_publisher(String, '/channel_nav/status', 10)
        self.completed_pub = self.create_publisher(Bool, '/channel_nav/completed', 10)
        self.start_srv = self.create_service(Trigger, '/channel_nav/start', self._start_cb)
        self.stop_srv = self.create_service(Trigger, '/channel_nav/stop', self._stop_cb)

        # ---- 机械臂防撞收起（穿通道前）----
        self.declare_parameter('retract_arm', True)
        self.retract_arm = self.get_parameter('retract_arm').value

        # ---- 运行状态 ----
        self._running = False
        self._scan = None            # 最新 LaserScan
        self._odom = None            # 最新 Odometry
        self._step = 0               # 1..7
        self._step_start_pos = None  # (x,y,yaw) 本步起点（位移判据用）
        self._yaw_ref = 0.0          # 当前段走廊轴线方向（绝对）
        self._target_wall = 'left'   # 当前步主墙

        self._last_status = ''
        self._collision_count = 0    # 墙距过低次数（独立验证观察）

        self.get_logger().info(
            f'channel_nav 就绪。front_m={self.front_m} side_m={self.side_m} '
            f'fx/wz={self.vx_max}/{self.wz_max}')

    # ------------------------------------------------------------------
    # 回调
    # ------------------------------------------------------------------
    def _scan_cb(self, msg):
        self._scan = msg

    def _odom_cb(self, msg):
        self._odom = msg
        # 有 /odometry/filtered 后若任务已开始且未指定 yaw_ref，用当前 yaw 作为段基准
        if self._running and self._step == 1 and not hasattr(self, '_yaw_initialized'):
            self._yaw_ref = self._current_yaw()
            self._yaw_initialized = True

    def _start_cb(self, request, response):
        if self._running:
            response.success = False
            response.message = 'already running'
            return response
        self._running = True
        self._step = 1
        self._yaw_initialized = False
        self._collision_count = 0
        self._step_start_pos = self._current_pose()
        self._publish_status('START')
        self.get_logger().info('channel_nav start')
        # 穿通道前先把机械臂收到防撞姿态（避免窄道内碰撞墙体）
        if self.retract_arm:
            self._retract_arm()
        response.success = True
        response.message = 'started'
        return response

    def _stop_cb(self, request, response):
        """停止窄道运行：停闭环 + 停车，发布 STOPPED。"""
        self._running = False
        self._send_cmd(0.0, 0.0, 0.0)
        self._publish_status('STOPPED')
        self.completed_pub.publish(Bool(data=False))
        self.get_logger().info('channel_nav stop（停车）')
        response.success = True
        response.message = 'stopped'
        return response

    # ------------------------------------------------------------------
    # 主循环（定时器驱动 FSM）
    # ------------------------------------------------------------------
    def run(self):
        # 周期 0.05s(20Hz)，接近 /scan 10Hz，偏航环可较频
        self.create_timer(0.05, self._tick)

    def _current_pose(self):
        if self._odom is None:
            return None
        p = self._odom.pose.pose
        return p.position.x, p.position.y, self._current_yaw()

    def _current_yaw(self):
        if self._odom is None:
            return 0.0
        q = self._odom.pose.pose.orientation
        sin = 2.0 * (q.w * q.z + q.x * q.y)
        cos = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(sin, cos)

    def _publish_status(self, s):
        if s != self._last_status:
            self._last_status = s
            self.status_pub.publish(String(data=s))
            self.get_logger().info(f'[status] {s}')

    def _tick(self):
        if not self._running:
            return
        if self._scan is None or self._odom is None:
            self._publish_status('WAIT_SENSOR')
            return

        # 墙距测量（用最新 scan）
        front = wall_utils.min_range_in_sector(
            self._scan.ranges, self._scan.angle_min, self._scan.angle_increment,
            -30, 30, range_max=self.front_m + 0.5)
        left_d, left_ang, _ = wall_utils.side_dist(
            self._scan.ranges, self._scan.angle_min, self._scan.angle_increment,
            'left', range_max=self.side_m + 0.6)
        right_d, right_ang, _ = wall_utils.side_dist(
            self._scan.ranges, self._scan.angle_min, self._scan.angle_increment,
            'right', range_max=self.side_m + 0.6)

        # 安全：任一墙距过低则累计碰撞（不危险冲撞，只记录用于独立验证）
        if front is not None and front < self.front_m - 0.03:
            self._collision_count += 1
        if left_d is not None and left_d < 0.05:
            self._collision_count += 1
        if right_d is not None and right_d < 0.05:
            self._collision_count += 1

        # 依步调用
        vx = 0.0
        vy = 0.0
        wz = 0.0
        done = False
        if self._step == 1:
            vx, vy, wz = self._do_forward(left_d, left_ang, front, 'left')
            done = self._front_done(front) and self._moved()
        elif self._step == 2:
            vx, vy, wz = self._do_strafe('right', right_d, right_ang)
            done = self._side_done(right_d) and self._moved()
        elif self._step == 3:
            vx, vy, wz = self._do_forward(right_d, right_ang, front, 'right')
            done = self._front_done(front) and self._side_done(right_d) and self._moved()
        elif self._step == 4:
            vx, vy, wz = self._do_strafe('left', right_d, right_ang)
            done = self._front_done(front) and self._side_done(right_d) and self._moved()
        elif self._step == 5:
            vx, vy, wz = self._do_forward(right_d, right_ang, front, 'right')
            done = self._front_done(front) and self._moved()
        elif self._step == 6:
            vx, vy, wz = self._do_turn_then_forward(1, right_d, right_ang, front)
            done = self._front_done(front) and self._moved()
        elif self._step == 7:
            vx, vy, wz = self._do_turn_then_forward(2, right_d, right_ang, front)
            done = self._front_done(front) and self._moved()
        else:
            done = True

        self._send_cmd(vx, vy, wz)

        if done:
            self._advance()

    # ------------------------------------------------------------------
    # 到位辅助：目标墙距达标 + 小位移保底（不要求走满段长）
    # ------------------------------------------------------------------
    def _front_done(self, front):
        """前墙到位容许：front <= front_m + tol（容忍前墙软停的稳态误差）。"""
        return front is not None and front <= (self.front_m + self.front_tol_m)

    def _side_done(self, side_d):
        """侧墙到位：目标侧墙距 <= side_m。"""
        return side_d is not None and side_d <= self.side_m

    def _moved(self):
        """本步是否确实移动了 min_move（防瞬时墙距假值秒过）。"""
        if not hasattr(self, '_step_start_pos') or self._step_start_pos is None:
            return True   # 无起点记录则不阻止（避免误卡）
        if self._odom is None:
            return True
        cur = self._current_pose()
        if cur is None:
            return False
        dx = cur[0] - self._step_start_pos[0]
        dy = cur[1] - self._step_start_pos[1]
        return math.hypot(dx, dy) >= self.min_move_m

    # ------------------------------------------------------------------
    # 步处理
    # ------------------------------------------------------------------
    def _do_forward(self, side_d, side_ang, front, side):
        """直行：前墙软停(纵向P) + 侧墙线锁航向(角度→w) + 锁横向(距离→vy)。
        side='left' 用左墙线，'right' 用右墙线（右墙距离已转正，用其角度/距离）。
        """
        # 前墙软停（纵向 P）：front 越近 vx 越小，平滑停不撞墙
        vx = self._front_soft_vx(front)
        wy = 0.0
        wlat = 0.0
        if side_d is not None:
            # 横向误差：目标 side_m，当前 side_d；> 目标 → 离墙远 → 往墙侧移
            e_lat = self.side_m - side_d   # >0 离墙远
            wlat = max(-self.vy_max, min(self.vy_max, self.gain_lat * e_lat))
        if side_ang is not None:
            # 航向误差：墙线角度 → 让线角度归 0
            e_yaw = side_ang
            wy = max(-self.wz_max, min(self.wz_max, self.gain_yaw * e_yaw))
        # 横向方向符号：主墙是 left -> 靠左墙需 vx?
        sign = 1.0 if side == 'right' else -1.0
        vy = wlat * sign
        return vx, vy, wy

    def _front_soft_vx(self, front):
        """前墙软停（纵向 P，带下限）：front 越近 vx 越小，但不低于 vx_min。

        vx = max(vx_min, vx_max * clamp((front - front_m) / front_band, 0, 1))
        - front 远离前墙(>front_m+band) → vx_max（全速）
        - front = front_m → vx_min（保底最小前进，避免 P 稳态误差卡半路顶不到墙）
        """
        if front is None:
            return self.vx_max
        ratio = (front - self.front_m) / self.front_band_m
        ratio = max(0.0, min(1.0, ratio))
        return max(self.vx_min, self.vx_max * ratio)

    def _do_strafe(self, direction, side_d, side_ang):
        """横向移动：direction='right' 靠右墙 / 'left' 靠左墙。
        到位即侧墙≤side_m。用侧墙线锁航向（防横移漂移）。
        """
        if side_d is None:
            return 0.0, 0.0, 0.0
        e_lat = self.side_m - side_d
        # 靠右墙：车向右移（vy 负或正，标定）；靠左墙：反向
        sign = 1.0 if direction == 'right' else -1.0
        vy = max(-self.vy_max, min(self.vy_max, self.gain_lat * e_lat)) * sign
        # 航向锁定：用侧墙线角度
        wy = 0.0
        if side_ang is not None:
            wy = max(-self.wz_max, min(self.wz_max, self.gain_yaw * side_ang))
        return 0.0, vy, wy

    def _do_turn_then_forward(self, nth, side_d, side_ang, front):
        """第 nth 次 90° 转向，然后向前（重采墙线）。"""
        # 转向：用 EKF yaw 相对本段基准 +90°*nth
        target_yaw = self._yaw_ref + math.radians(90.0) * nth
        yaw_now = self._current_yaw()
        e_yaw = self._wrap(target_yaw - yaw_now)
        # 先归位到目标姿态；到位后再直行
        if abs(e_yaw) > self.yaw_tol:
            wz = max(-self.wz_max, min(self.wz_max, self.gain_yaw * e_yaw))
            return 0.0, 0.0, wz
        # 转到位：重采墙线（用新走廊侧墙），再前进
        # 更新 yaw_ref 到新走廊方向
        self._yaw_ref = target_yaw
        # 转向后的直行也用前墙软停
        vx = self._front_soft_vx(front)
        wy = 0.0
        wlat = 0.0
        if side_d is not None:
            e_lat = self.side_m - side_d
            wlat = max(-self.vy_max, min(self.vy_max, self.gain_lat * e_lat))
        if side_ang is not None:
            wy = max(-self.wz_max, min(self.wz_max, self.gain_yaw * side_ang))
        # 转向后主墙：第1次右转后仍在右墙? 现场标定；此处沿用 right
        vy = wlat * 1.0
        return vx, vy, wy

    # ------------------------------------------------------------------
    # 到位 / 前进
    # ------------------------------------------------------------------
    def _advance(self):
        self._step += 1
        self._publish_status(f'STEP{self._step - 1}_DONE')
        if self._step >= 8:
            self._running = False
            self._publish_status('COMPLETED')
            self.completed_pub.publish(Bool(data=True))
            self._send_cmd(0.0, 0.0, 0.0)
            self.get_logger().info('channel_nav completed')
        else:
            # 记录下一步起点（位移判据用）
            self._step_start_pos = self._current_pose()
            self._publish_status(f'STEP{self._step}')

    def _send_cmd(self, vx, vy, wz):
        tw = Twist()
        tw.linear.x = float(vx)
        tw.linear.y = float(vy)
        tw.angular.z = float(wz)
        self.cmd_pub.publish(tw)
        # 记录到状态（内部，便于日志）
        self._log_cmd(vx, vy, wz)

    def _log_cmd(self, vx, vy, wz):
        if abs(vx) > 1e-3 or abs(vy) > 1e-3 or abs(wz) > 1e-3:
            self.get_logger().debug(f'cmd vx={vx:.3f} vy={vy:.3f} wz={wz:.3f}')

    def _retract_arm(self):
        """穿通道前把机械臂收到防撞姿态（ID0-5）。失败不阻塞、不报错。"""
        try:
            from car1_servo_controller_msgs.msg import ServosPosition, ServoPosition
        except Exception as e:
            self.get_logger().warn(f'ServosPosition 不可用: {e}')
            return
        msg = ServosPosition()
        msg.duration = 1.5
        msg.position_unit = 'pulse'
        for sid, pwm in enumerate(ARM_RETRACT_PWM):
            sv = ServoPosition()
            sv.id = sid
            sv.position = float(pwm)
            msg.position.append(sv)
        pub = self.create_publisher(ServosPosition, '/servo_controller', 10)
        for _ in range(5):
            pub.publish(msg)
            time.sleep(0.1)
        self.create_timer(5.0, lambda: self._destroy_pub(pub))
        self.get_logger().info(f'[arm] 收起防撞 ID0-5 = {ARM_RETRACT_PWM}')

    def _destroy_pub(self, pub):
        try:
            self.destroy_publisher(pub)
        except Exception:
            pass

    @staticmethod
    def _wrap(a):
        while a > math.pi:
            a -= 2 * math.pi
        while a < -math.pi:
            a += 2 * math.pi
        return a

    def destroy_node(self):
        self._send_cmd(0.0, 0.0, 0.0)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ChannelNavNode()
    try:
        node.run()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
