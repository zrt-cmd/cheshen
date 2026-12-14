"""国赛抓取节点：订阅 /explore/detected(CubeDetection, 含 base 位) → 调用 GraspSkill 抓取。

接口：
  订阅：/explore/detected(car1_national_msgs/CubeDetection)  —— 触发抓取（探索检出即抓）
  发布：/grasp/status(String), /grasp/result(car1_national_msgs/CubeDetection 复用 or std_msgs/String)
  服务：/grasp/reset, /grasp/abort(std_srvs/Trigger)
  调用：/servo_controller(ServosPosition PWM), /arm_controller/set_gripper, /cmd_vel(Twist)

流程：收到 detected → GraspSkill.grasp(x,y,z) → tick 推进（直接 IK → 不可达径向逼近 → 抓取/失败）
      完成发布 /grasp/result。
"""
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger
from geometry_msgs.msg import Twist

from car1_national_grasp.arm_skill import ArmSkill
from car1_national_grasp.grasp_skill import GraspSkill


class GraspNode(Node):
    def __init__(self):
        super().__init__('grasp_node')
        # 参数
        self.declare_parameter('vx_max', 0.10)
        self.declare_parameter('radial_step_m', 0.05)
        self.declare_parameter('max_approach', 3)
        self.declare_parameter('grasp_offset', [0.25, 0.0, 0.02, 3.14159])
        self.declare_parameter('max_grasp_height', 0.10)
        self.declare_parameter('empty_grasp_max', 2)
        self.declare_parameter('redetect_period', 0.5)
        self.declare_parameter('detected_topic', '/explore/detected')
        self.declare_parameter('grasp_service', '/cube_detector/detect')

        # cmd_vel publisher
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 1)

        # ArmSkill（拷贝 brics，整套 IK/夹爪/到位）
        self.arm = ArmSkill(self, dry_run=False)

        # CubeDetectSkill（重定位）
        self._detector = None
        try:
            from car1_national_perception.depth_locator import DepthLocator
            from car1_national_perception.cube_detect_skill import CubeDetectSkill
            loc = DepthLocator(self,
                               rgb_topic='/ascamera_hp60c/camera_publisher/rgb0/image',
                               depth_topic='/ascamera_hp60c/camera_publisher/depth0/image_raw',
                               use_tf=True)
            self._detector = CubeDetectSkill(self, service=self.get_parameter('grasp_service').value,
                                             locator=loc, pick='topmost')
        except Exception as e:
            self.get_logger().warn(f'[grasp] CubeDetectSkill 不可用，将按初始位抓取: {e}')

        # GraspSkill
        self.skill = GraspSkill(self, arm=self.arm, detector=self._detector,
                                cmd_pub=self.cmd_pub)
        self.skill.configure(
            vx_max=self.get_parameter('vx_max').value,
            radial_step_m=self.get_parameter('radial_step_m').value,
            max_approach=self.get_parameter('max_approach').value,
            grasp_offset=self.get_parameter('grasp_offset').value,
            max_grasp_height=self.get_parameter('max_grasp_height').value,
            empty_grasp_max=self.get_parameter('empty_grasp_max').value,
            redetect_period=self.get_parameter('redetect_period').value,
        )
        self.skill.status_cb = self._publish_status

        # 订阅 detected 触发抓取
        from car1_national_msgs.msg import CubeDetection
        self.create_subscription(CubeDetection, self.get_parameter('detected_topic').value,
                                 self._detected_cb, 10)

        # 服务
        self.create_service(Trigger, '/grasp/reset', self._srv_reset)
        self.create_service(Trigger, '/grasp/abort', self._srv_abort)

        # 发布
        self.status_pub = self.create_publisher(String, '/grasp/status', 10)
        self.result_pub = self.create_publisher(String, '/grasp/result', 10)

        self._busy = False
        self.create_timer(0.1, self._tick)

    def _detected_cb(self, msg):
        if self._busy:
            self.get_logger().warn('[grasp] 忙碌中，忽略新的 detected')
            return
        # 检查 has_depth：仅当有 base 位才抓
        if not msg.has_depth:
            self.get_logger().warn('[grasp] detected 无深度(base位)，忽略')
            return
        x, y, z = float(msg.x), float(msg.y), float(msg.z)
        self._busy = self.skill.grasp(x, y, z)
        self.get_logger().info(f'[grasp] 收到 detected base=(x={x:.3f} y={y:.3f} z={z:.3f}) → 抓取启动={self._busy}')

    def _tick(self):
        if not self._busy:
            return
        self.skill.tick()
        # 结束过渡
        if self.skill.state in (GraspSkill.ST_DONE, GraspSkill.ST_FAIL):
            self._busy = False
            res = self.skill.last_result or {}
            reason = res.get('reason', self.skill.state)
            self.result_pub.publish(String(data=reason))
            self.get_logger().info(f'[grasp] 结果: {reason}')

    def _publish_status(self, s):
        self.status_pub.publish(String(data=s))

    def _srv_reset(self, req, res):
        self.skill.reset()
        self._busy = False
        res.success = True
        res.message = 'grasp reset'
        return res

    def _srv_abort(self, req, res):
        self._busy = False
        self.skill.state = GraspSkill.ST_IDLE
        res.success = True
        res.message = 'grasp aborted'
        return res


def main(args=None):
    rclpy.init(args=args)
    node = GraspNode()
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