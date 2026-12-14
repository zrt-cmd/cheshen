"""探索节点：包装 ExploreSkill 成 ROS 节点（四边闭环 + 边走边 YOLO + 检出暂停续搜）。

接口：
  订阅：/scan(贴墙), /odometry/filtered(里程)
  服务：/explore/start, /explore/pause, /explore/resume, /explore/stop (std_srvs/Trigger)
  发布：/explore/status(String), /explore/detected(car1_national_msgs/CubeDetection), /cmd_vel(Twist)

检出流程：边走时周期调 /cube_detector/detect(use_latest_camera_frame) 得 bbox；
  再用 DepthLocator.get_pose(bbox) 深度反投影算 base_link 位；
  命中 → ExploreSkill.pause(target) → 发 /explore/detected(携带 x/y/z) 给下游抓取。
resume 后从断点续走。
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from std_srvs.srv import Trigger
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist

from car1_national_explore.explore import ExploreSkill


class ExploreNode(Node):
    def __init__(self):
        super().__init__('explore_node')
        self.declare_parameter('vx_max', 0.10)
        self.declare_parameter('wz_max', 0.6)
        self.declare_parameter('yaw_tol_deg', 2.0)
        self.declare_parameter('max_targets', 3)
        self.declare_parameter('loops_reverse', True)
        self.declare_parameter('waypoint_tol_m', 0.05)
        self.declare_parameter('detect_period', 0.12)
        self.declare_parameter('cube_service', '/cube_detector/detect')
        self.declare_parameter('rect_origin_x', 0.0)
        self.declare_parameter('rect_origin_y', 0.0)
        self.declare_parameter('rect_len', 1.8)
        self.declare_parameter('rect_wid', 1.35)
        self.declare_parameter('start_yaw', 0.0)

        # 配置 ExploreSkill
        self.skill = ExploreSkill(self)
        self.skill.configure(
            vx_max=self.get_parameter('vx_max').value,
            wz_max=self.get_parameter('wz_max').value,
            yaw_tol_deg=self.get_parameter('yaw_tol_deg').value,
            max_targets=self.get_parameter('max_targets').value,
            loops_reverse=self.get_parameter('loops_reverse').value,
            waypoint_tol_m=self.get_parameter('waypoint_tol_m').value,
        )
        self._detect_period = float(self.get_parameter('detect_period').value)
        self._cube_service = self.get_parameter('cube_service').value
        self._rect = {
            'ox': float(self.get_parameter('rect_origin_x').value),
            'oy': float(self.get_parameter('rect_origin_y').value),
            'len': float(self.get_parameter('rect_len').value),
            'wid': float(self.get_parameter('rect_wid').value),
            'yaw': float(self.get_parameter('start_yaw').value),
        }

        # 订阅
        self._scan = None
        self._odom = None
        self.create_subscription(LaserScan, '/scan', self._scan_cb, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odometry/filtered', self._odom_cb, 10)

        # 发布
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 1)
        self.status_pub = self.create_publisher(String, '/explore/status', 10)
        self.detected_pub = None
        try:
            from car1_national_msgs.msg import CubeDetection
            self.detected_pub = self.create_publisher(CubeDetection, '/explore/detected', 10)
            self._CubeDetection = CubeDetection
        except Exception as e:
            self.get_logger().warn(f'CubeDetection 不可用（先 build car1_national_msgs）: {e}')
            self._CubeDetection = None
        self.skill.cmd_pub = self.cmd_pub
        self.skill.status_cb = self._publish_status
        self.skill.detect_cb = self._on_detected

        # 服务
        self.create_service(Trigger, '/explore/start', self._srv_start)
        self.create_service(Trigger, '/explore/pause', self._srv_pause)
        self.create_service(Trigger, '/explore/resume', self._srv_resume)
        self.create_service(Trigger, '/explore/stop', self._srv_stop)

        # 检出 skill（YOLO + 深度定位）
        self.detect_skill = None
        self._init_depth_locator()

        # tick（服务式检测在 _tick 里周期调，但 ExploreSkill.tick 用 detect_fn）
        self._last_detect = 0.0
        self.create_timer(0.05, self._tick)

    def _init_depth_locator(self):
        """构建国赛 CubeDetectSkill（YOLO 检出 + DepthLocator 深度反投影算 base 位）。

        不可用则回退纯检出（无 3D）。
        """
        self.detect_skill = None
        try:
            from car1_national_perception.depth_locator import DepthLocator
            from car1_national_perception.cube_detect_skill import CubeDetectSkill
            loc = DepthLocator(self,
                               rgb_topic='/ascamera_hp60c/camera_publisher/rgb0/image',
                               depth_topic='/ascamera_hp60c/camera_publisher/depth0/image_raw',
                               use_tf=True)
            self.detect_skill = CubeDetectSkill(self, service=self._cube_service,
                                                locator=loc, pick='topmost')
            self.get_logger().info('[explore] 深度定位器 OK')
        except Exception as e:
            self.get_logger().warn(f'CubeDetectSkill 不可用，将只检出不定位: {e}')

    def _scan_cb(self, m): self._scan = m
    def _odom_cb(self, m):
        self._odom = m
        self.skill.update_odom(m)

    def _publish_status(self, s):
        self.status_pub.publish(String(data=s))

    # ---------- 检出 ----------
    def _detect_once(self):
        """用 CubeDetectSkill 检出+定位，返回带 base 位 dict 或 None。"""
        if self.detect_skill is None:
            return None
        det = self.detect_skill.detect(wait_timeout=0.1)
        return det if (det is not None and det.get('has_depth')) else None

    def _tick(self):
        self.skill.tick()
        # 走动期间才边走边检
        if self.skill.state in (ExploreSkill.ST_MOVING,):
            now = self.get_clock().now().nanoseconds / 1e9
            if now - self._last_detect >= self._detect_period:
                self._last_detect = now
                det = self._detect_once()      # 已含 YOLO 检出 + 深度定位（带 base 位）
                if det is not None:
                    self.skill.deliver_found(det)

    def _on_detected(self, det):
        """检出上报：发 /explore/detected（携带 base 位）给下游抓取。"""
        if self._CubeDetection is not None:
            d = self._CubeDetection()
            d.bbox = det.get('bbox', [0, 0, 0, 0])
            d.x = float(det.get('x', 0.0))
            d.y = float(det.get('y', 0.0))
            d.z = float(det.get('z', 0.0))
            d.confidence = float(det.get('confidence', 0.0))
            self.detected_pub.publish(d)
        self.get_logger().info(
            f'[explore] 检出物品 bbox={det.get("bbox")} base=(x={det.get("x")} '
            f'y={det.get("y")} z={det.get("z")}) → PAUSED')

    def _srv_start(self, req, res):
        poly = self._rect
        self.skill.set_path(poly['ox'], poly['oy'], poly['len'], poly['wid'], poly['yaw'])
        self._last_detect = 0.0
        res.success = True; res.message = 'explore started'
        return res
    def _srv_pause(self, req, res):
        self.skill.pause('service'); res.success = True; return res
    def _srv_resume(self, req, res):
        self.skill.resume(); res.success = True; return res
    def _srv_stop(self, req, res):
        self.skill.stop(); res.success = True; return res


def main(args=None):
    rclpy.init(args=args)
    node = ExploreNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()