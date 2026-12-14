#!/usr/bin/env python3
"""发送机械臂到预定义姿态

用法:
    python3 set_arm_pose.py pickup      # 抓取姿态
    python3 set_arm_pose.py drop        # 放置姿态
    python3 set_arm_pose.py observe     # 观察姿态
    python3 set_arm_pose.py retract     # 收起姿态
    python3 set_arm_pose.py navigation  # 导航姿态
    python3 set_arm_pose.py --list      # 列出所有可用姿态
"""
import sys
import yaml
from pathlib import Path
import rclpy
from rclpy.node import Node
from car1_servo_controller_msgs.msg import ServosPosition, ServoPosition

ARM_POSES_FILE = Path(__file__).parent / 'arm_poses.yaml'


def load_arm_poses():
    if not ARM_POSES_FILE.exists():
        raise FileNotFoundError(f"配置文件不存在: {ARM_POSES_FILE}")
    return yaml.safe_load(ARM_POSES_FILE.read_text())


class ArmPoseSender(Node):
    def __init__(self):
        super().__init__('arm_pose_sender')
        self.pub = self.create_publisher(ServosPosition, '/servo_controller', 10)

    def send_pose(self, pose_name, pose_config):
        msg = ServosPosition()
        msg.duration = float(pose_config.get('duration', 1.5))
        msg.position_unit = 'pulse'

        positions = pose_config['positions']
        joint_map = {
            'arm_joint1': 0, 'arm_joint2': 1, 'arm_joint3': 2,
            'arm_joint4': 3, 'arm_joint5': 4, 'r_joint': 5
        }

        for joint_name, servo_id in joint_map.items():
            if joint_name in positions:
                servo = ServoPosition()
                servo.id = servo_id
                servo.position = float(positions[joint_name])
                msg.position.append(servo)

        self.get_logger().info(f'发送姿态: {pose_name}')

        # 增加发送次数和间隔，提高成功率
        for i in range(5):
            self.pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.2)

        print(f"[OK] 已发送 {pose_name} 姿态 (duration={msg.duration}s)")
        print(f"     PWM: {', '.join(f'{j}={positions[j]}' for j in joint_map if j in positions)}")
        print(f"     建议等待 {msg.duration + 0.5:.1f}s 让机械臂移动到位")


def main():
    if '--list' in sys.argv or '-l' in sys.argv:
        poses = load_arm_poses()
        print("可用姿态:")
        for name, config in poses.items():
            pos = config['positions']
            print(f"  {name:<12} | joint2={pos['arm_joint2']:<4} (id1) | duration={config['duration']}s")
        return 0

    if len(sys.argv) < 2:
        print(__doc__)
        return 1

    pose_name = sys.argv[1]
    poses = load_arm_poses()

    if pose_name not in poses:
        print(f"[X] 未知姿态: {pose_name}")
        print(f"    可用: {', '.join(poses.keys())}")
        print(f"    运行 `python3 set_arm_pose.py --list` 查看详情")
        return 1

    rclpy.init()
    node = ArmPoseSender()
    try:
        node.send_pose(pose_name, poses[pose_name])
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main() or 0)
