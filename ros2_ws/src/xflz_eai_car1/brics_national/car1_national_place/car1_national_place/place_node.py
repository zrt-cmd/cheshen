"""国赛投放节点：订阅 /grasp/result(成功) → PlaceSkill 逐件投放（TTS 播报 + 进仓前 OCR + A/B/C）。

接口：
  订阅：/grasp/result(car1_national_msgs/CubeDetection or std_msgs/String) ——触发投放
  发布：/place/status(String), /place/result(String), TTS /interaction/tts/speak
  调用：/ocr_node/ocr(OCR), Nav2 action, /arm_controller/set_gripper, /servo_controller
"""
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import Twist

from car1_national_place.tts_skill import TtsSkill
from car1_national_place.warehouse_skill import WarehouseSkill
from car1_national_place.nav_skill import NavSkill
from car1_national_place.cube_classify_skill import CubeClassifySkill
from car1_national_place.place_skill import PlaceSkill
from car1_national_grasp.arm_skill import ArmSkill


class PlaceNode(Node):
    def __init__(self):
        super().__init__('place_node')
        self.declare_parameter('grasp_result_topic', '/grasp/result')
        self.declare_parameter('ocr_service', '/ocr_node/ocr')
        self.declare_parameter('warehouse_labels', 'warehouse_labels.yaml')
        self.declare_parameter('waypoints_file', 'waypoints.yaml')
        self.declare_parameter('grasp_item_topic', '/grasp/item')

        # 能力
        self.tts = TtsSkill(self)
        self.warehouse = WarehouseSkill(self, service=self.get_parameter('ocr_service').value,
                                        labels_file=self.get_parameter('warehouse_labels').value,
                                        simulate=False)
        self.nav = NavSkill(self, waypoints_file=self.get_parameter('waypoints_file').value)
        self.classify = CubeClassifySkill(self)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 1)
        self.arm = ArmSkill(self, dry_run=False)

        self.skill = PlaceSkill(self, nav=self.nav, warehouse=self.warehouse,
                                classify=self.classify, arm=self.arm, tts=self.tts,
                                cmd_pub=self.cmd_pub)
        self.skill.status_cb = self._publish_status

        # 订阅抓取结果（成功 → 投放）
        self.create_subscription(String, self.get_parameter('grasp_result_topic').value,
                                 self._grasp_result_cb, 10)

        # 发布
        self.status_pub = self.create_publisher(String, '/place/status', 10)
        self.result_pub = self.create_publisher(String, '/place/result', 10)

        self._busy = False
        self.create_timer(0.1, self._tick)

    def _grasp_result_cb(self, msg):
        # msg.data 为 'grasp ok' / 具体原因；仅成功触发投放
        if 'grasp' in msg.data.lower() or 'dinner' in msg.data:   # 占位；真实语义待定
            pass
        # 简化：收到 /grasp/result 即触发投放（内容由外部确定成功）
        if self._busy:
            self.get_logger().warn('[place] 忙碌中，忽略新的抓取结果')
            return
        self._busy = self.skill.start()
        self.get_logger().info(f'[place] 收到抓取结果，启动投放={self._busy}')

    def _tick(self):
        if not self._busy:
            return
        self.skill.tick()
        if self.skill.state in (PlaceSkill.ST_DONE, PlaceSkill.ST_FAIL):
            self._busy = False
            res = self.skill.last_result or {}
            reason = res.get('success') and 'placed' or 'place failed'
            self.result_pub.publish(String(data=reason))
            self.get_logger().info(f'[place] 结果: {reason}')

    def _publish_status(self, s):
        self.status_pub.publish(String(data=s))


def main(args=None):
    rclpy.init(args=args)
    node = PlaceNode()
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