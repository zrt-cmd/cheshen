#!/usr/bin/env python3
"""交互式采集 waypoint

用法:
    先启动导航栈 (提供 map -> base_link TF), 遥控/拖动机器人到目标位姿:
        ros2 launch car1_navigation navigation.launch.py \\
            map_file:=/home/iflytek/ros2_ws/src/xflz_eai_car1/brics/maps/brics_prelim_field_nav.yaml

    然后运行本脚本:
        python3 record_waypoint.py                 # 追加模式, 交互命名
        python3 record_waypoint.py --name parking  # 直接命名一个点
        python3 record_waypoint.py --list          # 列出已有 waypoints
"""
import argparse
import os
import sys
from pathlib import Path
import tempfile
import time

from .utils.yaml_loader import _config_dir

import rclpy
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener
import yaml
import math


def euler_from_quaternion(q):
    """四元数 [x, y, z, w] 转欧拉角 [roll, pitch, yaw]"""
    x, y, z, w = q
    t0 = 2.0 * (w * x + y * z)
    t1 = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(t0, t1)

    t2 = 2.0 * (w * y - z * x)
    t2 = max(-1.0, min(1.0, t2))
    pitch = math.asin(t2)

    t3 = 2.0 * (w * z + x * y)
    t4 = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(t3, t4)

    return roll, pitch, yaw

WAYPOINTS_FILE = (_config_dir() / 'waypoints.yaml').resolve()


class WaypointRecorder(Node):
    def __init__(self):
        super().__init__('waypoint_recorder')
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)

    def get_pose(self, target='base_link', source='map', timeout_sec=3.0):
        """返回 (x, y, yaw) 或 None"""
        deadline = time.monotonic() + timeout_sec
        previous, previous_stamp = None, 0
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.2)
            try:
                t = self.buffer.lookup_transform(source, target, rclpy.time.Time())
            except Exception:
                continue
            stamp = rclpy.time.Time.from_msg(t.header.stamp).nanoseconds
            age = (self.get_clock().now().nanoseconds - stamp) * 1e-9
            if not -.6 <= age <= .6 or stamp <= previous_stamp:
                continue
            q = t.transform.rotation
            _, _, yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])
            pose = (t.transform.translation.x, t.transform.translation.y, yaw)
            if (previous is not None and math.dist(previous[:2], pose[:2]) <= .008
                    and abs(math.remainder(pose[2] - previous[2], math.tau)) <= .015):
                return pose
            previous, previous_stamp = pose, stamp
        return None


def load_yaml():
    if not WAYPOINTS_FILE.exists():
        return {'waypoints': {}}
    data = yaml.safe_load(WAYPOINTS_FILE.read_text()) or {}
    data.setdefault('waypoints', {})
    if data['waypoints'] is None:
        data['waypoints'] = {}
    return data


def save_yaml(data):
    header = (
        "# BRICS-FS-57 场地关键位姿\n"
        "# 坐标系: map (SLAM 原点)\n"
        "# 单位: x/y 米, yaw 弧度\n"
        "# 采集方式: 遥控机器人到位后运行 record_waypoint.py 追加\n"
        "#\n"
        "# 每个 waypoint 支持字段:\n"
        "#   x, y, yaw        必填, 位姿\n"
        "#   description      可选, 用途说明\n"
        "#   task             可选, 到达后执行的任务名 (由 waypoint_mission.py 分派)\n"
        "#                    留空/不写 = 只导航不做任务\n\n"
    )
    body = yaml.safe_dump(data, allow_unicode=True, sort_keys=False, default_flow_style=False)
    with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', delete=False,
                                     dir=WAYPOINTS_FILE.parent) as temporary:
        temporary.write(header + body)
        temporary.flush()
        os.fsync(temporary.fileno())
    try:
        os.chmod(temporary.name, WAYPOINTS_FILE.stat().st_mode & 0o777)
        os.replace(temporary.name, WAYPOINTS_FILE)
    finally:
        Path(temporary.name).unlink(missing_ok=True)


def cmd_list():
    data = load_yaml()
    wps = data.get('waypoints') or {}
    if not wps:
        print("(空) 还没有采集任何 waypoint")
        return
    print(f"已采集 {len(wps)} 个 waypoint:")
    print(f"{'name':<15} {'x':>8} {'y':>8} {'yaw':>8}  task/desc")
    for name, wp in wps.items():
        task = wp.get('task') or ''
        desc = wp.get('description') or ''
        print(f"{name:<15} {wp['x']:>8.3f} {wp['y']:>8.3f} {wp['yaw']:>8.3f}  {task} {desc}")


def cmd_record(args):
    rclpy.init()
    node = WaypointRecorder()
    try:
        pose = node.get_pose()
        if pose is None:
            print("[X] 无法获取 map -> base_link TF, 请确认导航栈/AMCL 已启动且定位收敛")
            return 1
        x, y, yaw = pose
        print(f"[OK] 当前位姿: x={x:.3f}, y={y:.3f}, yaw={yaw:.3f} rad")

        if args.pose:
            return 0
        name = args.name
        if not name:
            name = input("waypoint 名称 (回车取消): ").strip()
            if not name:
                print("已取消")
                return 0
        desc = args.description
        if desc is None:
            desc = input("描述 (可留空): ").strip()
        task = args.task
        if task is None:
            task = input("任务名 (可留空, 例如 pickup / drop / ocr): ").strip()

        data = load_yaml()
        if name in data['waypoints'] and not args.overwrite:
            confirm = input(f"'{name}' 已存在, 覆盖? [y/N]: ").strip().lower()
            if confirm != 'y':
                print("已取消")
                return 0

        entry = dict(data['waypoints'].get(name, {}), x=round(x, 4),
                     y=round(y, 4), yaw=round(yaw, 6))
        if desc:
            entry['description'] = desc
        if task:
            entry['task'] = task
        data['waypoints'][name] = entry
        save_yaml(data)
        print(f"[OK] 已保存到 {WAYPOINTS_FILE}")
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main():
    p = argparse.ArgumentParser(description="采集 waypoint (基于 map -> base_link TF)")
    p.add_argument('--pose', action='store_true', help='只读取当前位姿，不写航点')
    p.add_argument('--overwrite', action='store_true', help='更新已存在的指定航点')
    p.add_argument('--list', action='store_true', help='列出已有 waypoints')
    p.add_argument('--name', help='waypoint 名称 (不给则交互式输入)')
    p.add_argument('--description', help='描述, 不给则交互式输入 (空字符串跳过)')
    p.add_argument('--task', help='任务名, 不给则交互式输入 (空字符串跳过)')
    args = p.parse_args()

    if args.list:
        cmd_list()
        return 0
    return cmd_record(args)


if __name__ == '__main__':
    sys.exit(main() or 0)
