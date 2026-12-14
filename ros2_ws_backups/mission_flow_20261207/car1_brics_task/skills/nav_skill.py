"""导航能力封装：Nav2 /navigate_to_pose action 异步导航（tick 驱动）。

go_to 为异步风格：发出 goal 后返回 running，每 tick 重复调用推进，
直到到达（ok）或失败/超时（fail）。由状态机每 0.1s tick 驱动。
"""
import time

from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus
import rclpy
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

from .base_skill import SkillResult
from ..utils.yaml_loader import load_config
from ..utils.geo_utils import yaw_to_quat, quat_to_yaw, wrap_pi


class NavSkill:
    def __init__(self, node, waypoints_file='waypoints.yaml', nav_timeout=90.0,
                 action='/navigate_to_pose', simulate=False, arrive_dev=0.10):
        self._node = node
        self._nav_timeout = nav_timeout
        self._action_name = action
        self._simulate = simulate
        self._arrive_dev = arrive_dev   # 到位偏差阈值（米），超时后据此判定放过/重试
        data = load_config(waypoints_file)
        self._waypoints = data.get('waypoints', {})

        from rclpy.action import ActionClient
        self._ac = ActionClient(self._node, NavigateToPose, action)
        self._goal_future = None       # send_goal_async 的 Future
        self._goal_handle = None
        self._result_future = None     # get_result_async 的 Future
        self._current = None
        self._start_time = 0.0

        # 当前位姿（map 系）查询：用于导航超时后的到位判定
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, node)

    # ---------- 到位判定 ----------

    def _deviation(self, x, y, yaw) -> float | None:
        """返回地图坐标相对目标 (x,y,yaw) 的水平距离（米）；TF 不可用返回 None。"""
        try:
            t = self._tf_buffer.lookup_transform(
                'map', 'base_link', rclpy.time.Time())
        except Exception:
            return None
        dx = t.transform.translation.x - float(x)
        dy = t.transform.translation.y - float(y)
        return (dx * dx + dy * dy) ** 0.5

    # ---------- 就绪 ----------

    def wait_until_ready(self, timeout=60.0):
        """等待 Nav2 action server 可用（阻塞，INIT 态调用一次）。"""
        if self._simulate:
            return
        if not self._ac.wait_for_server(timeout_sec=timeout):
            raise RuntimeError('Nav2 action server not available')

    def is_server_ready(self) -> bool:
        return self._ac.server_is_available()

    def is_active(self) -> bool:
        """当前是否已有导航 goal 发送中或等待 result。"""
        return self._goal_future is not None or self._result_future is not None

    # ---------- 查询 ----------

    def pose_of(self, name: str):
        wp = self._waypoints.get(name)
        if wp is None:
            raise KeyError(f'unknown waypoint: {name}')
        return wp['x'], wp['y'], wp['yaw']

    def waypoint_names(self):
        return list(self._waypoints.keys())

    def _make_pose(self, x, y, yaw) -> PoseStamped:
        p = PoseStamped()
        p.header.frame_id = 'map'
        p.header.stamp = self._node.get_clock().now().to_msg()
        p.pose.position.x = float(x)
        p.pose.position.y = float(y)
        p.pose.orientation = yaw_to_quat(yaw)
        return p

    def _arrived_or_retry(self, name) -> SkillResult:
        """目标点附近判定：偏差 < arrive_dev 放过（当作已到位）；否则 fail 触发上层重试。

        TF 不可用（无法判定偏差）时保守返回 fail，宁可重试也不误判到位。
        """
        try:
            x, y, yaw = self.pose_of(name)
        except KeyError:
            return SkillResult.fail(f'unknown waypoint for arrival check: {name}')
        dev = self._deviation(x, y, yaw)
        if dev is None:
            return SkillResult.fail('nav arrive deviation unknown (tf)')
        if dev <= self._arrive_dev:
            self._node.get_logger().info(
                f'[nav] {name} 到达（偏差 {dev*100:.0f}cm < {self._arrive_dev*100:.0f}cm）')
            return SkillResult.ok(data={'waypoint': name, 'deviation': dev})
        self._node.get_logger().warn(
            f'[nav] {name} 未到位（偏差 {dev*100:.0f}cm > {self._arrive_dev*100:.0f}cm），重试')
        return SkillResult.fail(f'nav not arrived: dev {dev*100:.0f}cm')

    # ---------- 导航 ----------

    def go_to(self, name: str, timeout: float | None = None) -> SkillResult:
        """异步导航到 waypoint。running/ok/fail。"""
        # 1) 有进行中的 goal，推进
        if self._goal_future is not None:
            if not self._goal_future.done():
                if time.time() - self._start_time > (timeout or self._nav_timeout):
                    self.cancel_async()
                    return SkillResult.fail('navigation goal acceptance timeout')
                return SkillResult.running()  # 等 goal accepted
            self._goal_handle = self._goal_future.result()
            self._goal_future = None
            if not self._goal_handle.accepted:
                self._clear()
                return SkillResult.fail('goal rejected')
            self._result_future = self._goal_handle.get_result_async()
            return SkillResult.running()

        if self._result_future is not None:
            if self._result_future.done():
                target = self._current
                try:
                    result = self._result_future.result()
                except Exception as exc:
                    self._clear()
                    return SkillResult.fail(f'navigation result failed: {exc}')
                self._clear()
                if result is None or result.status != GoalStatus.STATUS_SUCCEEDED:
                    return SkillResult.fail(
                        f'navigation did not succeed: {getattr(result, "status", None)}')
                return self._arrived_or_retry(target)
            if time.time() - self._start_time > (timeout or self._nav_timeout):
                self._node.get_logger().warn(f'[nav] {self._current} 导航超时，取消')
                self._cancel_and_clear()
                return SkillResult.fail('navigation timeout')
            return SkillResult.running()

        # 2) 发起新 goal
        if name not in self._waypoints:
            return SkillResult.fail(f'unknown waypoint: {name}')
        if self._simulate:
            self._node.get_logger().info(f'[nav][simulate] -> {name}')
            return SkillResult.ok(data={'waypoint': name})
        x, y, yaw = self.pose_of(name)
        goal = NavigateToPose.Goal()
        goal.pose = self._make_pose(x, y, yaw)
        self._node.get_logger().info(f'[nav] -> {name} ({x:.3f},{y:.3f},{yaw:.3f})')
        self._current = name
        self._start_time = time.time()
        self._goal_future = self._ac.send_goal_async(goal)
        return SkillResult.running()

    def cancel(self):
        self.cancel_async()

    def cancel_async(self):
        """fire-and-forget 取消当前导航 goal（不等待响应，无 executor 依赖）。

        用于 Ctrl+C 关闭路径：executor 即将 shutdown，不能阻塞等 cancel 响应；
        把取消请求发出即可，Nav2 收到后会自行停止。残余 goal 由 shutdown.sh 的
        `ros2 action cancel /navigate_to_pose` 兜底。
        """
        try:
            if self._goal_handle is not None:
                self._goal_handle.cancel_goal_async()
            elif self._goal_future is not None:
                # Stop may arrive before Nav2 accepts the goal. Cancel it on acceptance.
                def cancel_late_goal(future):
                    try:
                        handle = future.result()
                        if handle is not None and handle.accepted:
                            handle.cancel_goal_async()
                    except Exception as exc:
                        self._node.get_logger().warn(f'late goal cancellation failed: {exc}')
                self._goal_future.add_done_callback(cancel_late_goal)
        except Exception:
            pass
        self._clear()

    def set_initial_pose(self, x, y, yaw):
        """发布 /initialpose 用于二次定位（RETURN_PARKING 失败恢复）。"""
        from geometry_msgs.msg import PoseWithCovarianceStamped
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self._node.get_clock().now().to_msg()
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.orientation = yaw_to_quat(yaw)
        # 保守协方差，触发 AMCL 重定位
        msg.pose.covariance[0] = 0.1
        msg.pose.covariance[7] = 0.1
        msg.pose.covariance[35] = 0.1
        pub = self._node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        for _ in range(5):
            pub.publish(msg)
            time.sleep(0.1)
        self._node.destroy_publisher(pub)

    # ---------- 内部 ----------

    def _clear(self):
        self._goal_future = None
        self._goal_handle = None
        self._result_future = None
        self._current = None

    def _cancel_and_clear(self):
        self.cancel_async()
