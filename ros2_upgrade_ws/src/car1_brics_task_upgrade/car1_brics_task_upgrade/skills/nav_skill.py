"""导航能力封装：Nav2 /navigate_to_pose action 异步导航（tick 驱动）。

go_to 为异步风格：发出 goal 后返回 running，每 tick 重复调用推进，
直到到达（ok）或失败/超时（fail）。由状态机每 0.1s tick 驱动。
"""
import math
import time

from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import ComputePathToPose, NavigateToPose, Spin
from nav2_msgs.srv import IsPathValid, ManageLifecycleNodes
from action_msgs.msg import GoalStatus
import rclpy
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

from .base_skill import SkillResult, wait_future
from ..utils.yaml_loader import load_config
from ..utils.geo_utils import yaw_to_quat, quat_to_yaw, wrap_pi


class NavSkill:
    _TERMINAL_GOAL_STATES = (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED,
                             GoalStatus.STATUS_ABORTED)
    _CANCEL_GRACE_S = 5.0
    _LIFECYCLE_TIMEOUT_S = 25.0

    def __init__(self, node, waypoints_file='waypoints.yaml', nav_timeout=90.0,
                 action='/navigate_to_pose', simulate=False, arrive_dev=0.10):
        self._node = node
        self._nav_timeout = nav_timeout
        self._action_name = action
        self._simulate = simulate
        self._arrive_dev = arrive_dev   # 到位偏差阈值（米），超时后据此判定放过/重试
        self._waypoints_file = waypoints_file
        self.reload_waypoints()

        from rclpy.action import ActionClient
        self._ac = ActionClient(self._node, NavigateToPose, action)
        self._spin = ActionClient(self._node, Spin, '/pickup_search_spin')
        self._planner = ActionClient(self._node, ComputePathToPose, '/compute_path_to_pose')
        self._path_check = node.create_client(IsPathValid, '/is_path_valid')
        self._nav_lifecycle = node.create_client(
            ManageLifecycleNodes, '/lifecycle_manager_navigation/manage_nodes')
        self._spin_lifecycle = node.create_client(
            ManageLifecycleNodes, '/pickup_spin_lifecycle/manage_nodes')
        self._recovery_client = None
        self._recovery_future = None
        self._recovery_at = 0.0
        self._clear()
        self._start_time = 0.0

        # 当前位姿（map 系）查询：用于导航超时后的到位判定
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, node)

    # ---------- 到位判定 ----------

    def read_pose(self, frame='map', *, stamp_ns=None):
        """Read the current base pose, or the pose at a camera frame timestamp."""
        time_at = (rclpy.time.Time() if stamp_ns is None else rclpy.time.Time(
            nanoseconds=stamp_ns, clock_type=self._node.get_clock().clock_type))
        try:
            transform = self._tf_buffer.lookup_transform(frame, 'base_link', time_at)
        except Exception:
            return None
        stamp = rclpy.time.Time.from_msg(transform.header.stamp)
        age = (self._node.get_clock().now() - stamp).nanoseconds * 1e-9
        pose = transform.transform
        values = (pose.translation.x, pose.translation.y, quat_to_yaw(pose.rotation))
        return values if -.5 <= age <= .7 and all(map(math.isfinite, values)) else None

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
        return self._simulate or self._ac.server_is_ready()

    def is_active(self) -> bool:
        """当前是否已有导航 goal 发送中或等待 result。"""
        return (self._goal_future is not None or self._goal_handle is not None
                or self._recovery_client is not None)

    # ---------- 查询 ----------

    def reload_waypoints(self):
        waypoints = load_config(self._waypoints_file).get('waypoints')
        if not isinstance(waypoints, dict) or not waypoints:
            raise ValueError('航点配置为空')
        for name, point in waypoints.items():
            if (not isinstance(point, dict)
                    or not all(isinstance(point.get(key), (float, int))
                               and math.isfinite(point[key]) for key in ('x', 'y', 'yaw'))):
                raise ValueError(f'航点 {name} 的坐标不完整')
        self._waypoints = waypoints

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

    def go_to(self, name: str, timeout: float | None = None, *,
              behavior_tree='') -> SkillResult:
        """异步导航到 waypoint。running/ok/fail。"""
        if name not in self._waypoints:
            return SkillResult.fail(f'unknown waypoint: {name}')
        return self._move(name, timeout, behavior_tree=behavior_tree)

    def go_to_pose(self, pose, timeout, *, behavior_tree=''):
        """Navigate to a temporary map pose without editing named waypoints."""
        return self._move(tuple(pose), timeout, behavior_tree=behavior_tree)

    def spin(self, angle, timeout):
        """Use Nav2's collision-checked in-place rotation."""
        return self._move(('spin', angle), timeout)

    def check_pickup_path(self, target, other_cubes):
        """Check the proposed station and keep the path clear of visible cubes."""
        if not self._planner.server_is_ready() or not self._path_check.service_is_ready():
            return SkillResult.fail('Nav2 planner or path validator unavailable')
        goal = ComputePathToPose.Goal(goal=self._make_pose(*target), planner_id='GridBased')
        result = wait_future(self._node, self._planner.send_goal_async(goal), timeout=3.0)
        if not result.success or result.data is None or not result.data.accepted:
            return SkillResult.fail('pickup planning request failed')
        result = wait_future(self._node, result.data.get_result_async(), timeout=6.0)
        if not result.success or getattr(result.data, 'status', None) != GoalStatus.STATUS_SUCCEEDED:
            return SkillResult.fail('no valid pickup plan')
        path = result.data.result.path
        points = [(p.pose.position.x, p.pose.position.y) for p in path.poses]
        if not points or math.dist(points[-1], target[:2]) > .06:
            return SkillResult.fail('pickup path does not reach the station')
        if any(math.dist(point, cube) < .25 for cube in other_cubes for point in points):
            return SkillResult.fail('pickup path passes too close to another cube')
        validity = wait_future(
            self._node, self._path_check.call_async(IsPathValid.Request(path=path)), timeout=3.0)
        if not validity.success or not getattr(validity.data, 'is_valid', False):
            return SkillResult.fail('pickup path failed collision checking')
        return SkillResult.ok()

    def _move(self, target, timeout, *, behavior_tree=''):
        if self._cancelling or self._recovery_client is not None:
            return SkillResult.running()
        if self._current is not None and target != self._current:
            self.cancel_async()
            return SkillResult.running()

        # 1) 有进行中的 goal，推进
        if self._goal_future is not None:
            if not self._goal_future.done():
                if time.time() - self._start_time > (timeout or self._nav_timeout):
                    self.cancel_async()
                    return SkillResult.fail('navigation goal acceptance timeout')
                return SkillResult.running()  # 等 goal accepted
            try:
                self._goal_handle = self._goal_future.result()
            except Exception as exc:
                self.cancel_async()
                return SkillResult.fail(f'navigation goal acceptance failed: {exc}')
            self._goal_future = None
            if self._goal_handle is None or not self._goal_handle.accepted:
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
                    self.cancel_async()
                    return SkillResult.fail(f'navigation result failed: {exc}')
                status = getattr(result, 'status', None)
                if status not in self._TERMINAL_GOAL_STATES:
                    self.cancel_async()
                    return SkillResult.fail(f'navigation terminal state unknown: {status}')
                self._clear()
                if status != GoalStatus.STATUS_SUCCEEDED:
                    return SkillResult.fail(f'navigation did not succeed: {status}')
                if isinstance(target, str):
                    return self._arrived_or_retry(target)
                if target[0] == 'spin':
                    return SkillResult.ok()
                actual = self.read_pose()
                if (actual is None or math.dist(actual[:2], target[:2]) > .07
                        or abs(wrap_pi(actual[2] - target[2])) > .09):
                    return SkillResult.fail('dynamic navigation pose not confirmed')
                return SkillResult.ok()
            if time.time() - self._start_time > (timeout or self._nav_timeout):
                self._node.get_logger().warn(f'[nav] {self._current} 导航超时，取消')
                self.cancel_async()
                return SkillResult.fail('navigation timeout')
            return SkillResult.running()

        if self._simulate:
            self._node.get_logger().info(f'[nav][simulate] -> {target}')
            return SkillResult.ok(data={'waypoint': target})
        if isinstance(target, tuple) and target[0] == 'spin':
            if not self._spin.server_is_ready():
                return SkillResult.fail('pickup search spin action unavailable')
            goal = Spin.Goal()
            goal.target_yaw = float(target[1])
            goal.time_allowance.sec = int(timeout)
            client = self._spin
        else:
            pose = self.pose_of(target) if isinstance(target, str) else target
            goal = NavigateToPose.Goal()
            goal.pose = self._make_pose(*pose)
            goal.behavior_tree = behavior_tree
            client = self._ac
        self._node.get_logger().info(f'[nav] -> {target}')
        self._goal_future = client.send_goal_async(goal)
        self._current = target
        self._start_time = time.time()
        return SkillResult.running()

    def cancel(self):
        self.cancel_async()

    def cancel_async(self):
        """Request cancellation and retain the old goal until it finishes."""
        if self._recovery_client is not None:
            return
        if (self._goal_handle is not None
                and self._goal_handle.status in self._TERMINAL_GOAL_STATES):
            self._clear()
            return
        if self._cancelling:
            if self._goal_handle is not None and time.monotonic() >= self._cancel_retry_at:
                self._request_cancel()
            return
        if not self.is_active():
            return
        self._cancelling = True
        self._cancel_deadline = time.monotonic() + self._CANCEL_GRACE_S
        if self._goal_handle is None:
            self._goal_future.add_done_callback(self._cancel_after_acceptance)
        else:
            self._request_cancel()

    def _cancel_after_acceptance(self, future):
        if future is not self._goal_future:
            return
        try:
            handle = future.result()
        except Exception as exc:
            self._node.get_logger().error(f'cannot confirm previous navigation goal: {exc}')
            return
        if handle is None or not handle.accepted:
            self._clear()
            return
        self._goal_handle = handle
        self._goal_future = None
        self._request_cancel()

    def _send_cancel_request(self):
        self._cancel_retry_at = time.monotonic() + 1.0
        try:
            self._goal_handle.cancel_goal_async()
        except Exception as exc:
            self._node.get_logger().error(f'navigation cancel request failed: {exc}')

    def _request_cancel(self):
        self._send_cancel_request()
        try:
            if self._result_future is None:
                self._result_future = self._goal_handle.get_result_async()
            if self._cancel_result_future is not self._result_future:
                self._cancel_result_future = self._result_future
                self._result_future.add_done_callback(self._finish_cancel)
        except Exception as exc:
            self._node.get_logger().error(f'cannot track navigation cancellation: {exc}')

    def _finish_cancel(self, future):
        if future is not self._result_future:
            return
        try:
            result = future.result()
        except Exception as exc:
            self._node.get_logger().error(f'cannot confirm navigation stopped: {exc}')
            self._result_future = None
            return
        status = getattr(result, 'status', None)
        if status in self._TERMINAL_GOAL_STATES:
            self._clear()
        else:
            self._node.get_logger().error(f'no terminal result after navigation cancel: {status}')
            self._result_future = None

    def recover_cancel(self):
        """Advance cancellation while the mission has the chassis stopped."""
        now = time.monotonic()
        commands = ManageLifecycleNodes.Request
        if self._recovery_client is None:
            self.cancel_async()
            if not self.is_active() or now < max(self._cancel_deadline, self._recovery_at):
                return
            is_spin = isinstance(self._current, tuple) and self._current[0] == 'spin'
            client = self._spin_lifecycle if is_spin else self._nav_lifecycle
            if not client.service_is_ready():
                self._node.get_logger().warn('[nav] 取消超时，等待导航恢复服务')
                self._recovery_at = now + 3.0
                return
            self._node.get_logger().warn('[nav] 取消超时，重置对应导航服务')
            self._recovery_client = client
            self._recovery_command = commands.RESET

        future = self._recovery_future
        if future is not None:
            if not future.done() and now < self._recovery_at:
                return
            self._recovery_future = None
            success = (future.done() and not future.cancelled()
                       and future.exception() is None and future.result().success)
            if not future.done():
                future.cancel()
            if success and self._recovery_command == commands.STARTUP:
                self._clear()
                self._recovery_client = None
                self._recovery_at = 0.0
                self._node.get_logger().info('[nav] 导航恢复完成，继续原任务')
                return
            # Try startup even if reset's reply was lost. Startup only succeeds
            # once the managed nodes have been cleaned up.
            self._recovery_command = (commands.STARTUP if self._recovery_command == commands.RESET
                                      else commands.RESET)
            self._recovery_at = now if success else now + 3.0
            if not success:
                self._node.get_logger().warn('[nav] 导航恢复未完成，底盘保持停止并重试')
            return

        client = self._recovery_client
        if now < self._recovery_at:
            return
        if client.service_is_ready():
            self._recovery_future = client.call_async(commands(command=self._recovery_command))
            self._recovery_at = now + self._LIFECYCLE_TIMEOUT_S
        else:
            self._node.get_logger().warn('[nav] 等待导航恢复服务重新上线')
            self._recovery_at = now + 3.0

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
        self._cancel_result_future = None
        self._current = None
        self._cancelling = False
        self._cancel_retry_at = 0.0
        self._cancel_deadline = 0.0
