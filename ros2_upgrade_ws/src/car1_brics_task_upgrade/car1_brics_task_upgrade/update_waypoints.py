"""按编号把当前地图位姿保存到升级版选拔赛航点。"""

import argparse
from contextlib import contextmanager
from datetime import datetime
import fcntl
import math
import os
from pathlib import Path
import stat
import sys
from tempfile import NamedTemporaryFile
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.time import Time
from rclpy.utilities import remove_ros_args
from tf2_ros import Buffer, TransformException, TransformListener
import yaml
from yaml.nodes import MappingNode, ScalarNode

from .utils.yaml_loader import config_path, load_config


WAYPOINTS = {
    1: ('pickup_1', '第一个领取点'),
    2: ('pickup_2', '第二个领取点'),
    3: ('pickup_3', '第三个领取点'),
    4: ('warehouse_scan', '仓库观察位'),
    5: ('warehouse_A', 'A 仓投放点'),
    6: ('warehouse_B', 'B 仓投放点'),
    7: ('warehouse_C', 'C 仓投放点'),
    8: ('parking', '返航停车点'),
}
_POSE_FIELDS = ('x', 'y', 'yaw')


def _mapping_item(node, name):
    if isinstance(node, MappingNode):
        for key, value in node.value:
            if isinstance(key, ScalarNode) and key.value == name:
                return value
    raise ValueError(f'配置中找不到 {name}')


def _replace_pose(text, name, pose):
    root = yaml.compose(text, Loader=yaml.SafeLoader)
    entry = _mapping_item(_mapping_item(root, 'waypoints'), name)
    replacements = []
    values = {}
    for field, value in zip(_POSE_FIELDS, pose):
        scalar = _mapping_item(entry, field)
        if not isinstance(scalar, ScalarNode) or scalar.tag not in (
                'tag:yaml.org,2002:int', 'tag:yaml.org,2002:float'):
            raise ValueError(f'航点 {name} 的 {field} 必须是数字')
        encoded = f'{value:.6f}'
        values[field] = float(encoded)
        replacements.append((scalar.start_mark.index, scalar.end_mark.index, encoded))

    updated = text
    for start, end, number in sorted(replacements, reverse=True):
        updated = updated[:start] + number + updated[end:]
    expected = yaml.safe_load(text)
    expected['waypoints'][name] = dict(expected['waypoints'][name], **values)
    if yaml.safe_load(updated) != expected:
        raise ValueError(f'更新 {name} 时影响其他配置')
    return updated


@contextmanager
def _locked_waypoints(backup_dir):
    backup_dir = Path(backup_dir)
    backup_dir.mkdir(parents=True, exist_ok=True)
    with (backup_dir / '.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        yield backup_dir


def _backup_waypoints(path, backup_dir):
    """Capture a complete copy before starting an editing session."""
    with _locked_waypoints(backup_dir) as directory:
        original = path.read_bytes()
        stamp = datetime.now().strftime('%Y%m%d_%H%M%S_%f')
        backup = directory / f'waypoints_{stamp}.yaml'
        output = backup.open('xb')
        try:
            with output:
                output.write(original)
                output.flush()
                os.fsync(output.fileno())
        except OSError:
            backup.unlink(missing_ok=True)
            raise
    return backup


def update_waypoint(path, name, pose, backup_dir):
    """Update a single pose in the mission YAML."""
    if len(pose) != len(_POSE_FIELDS) or not all(map(math.isfinite, pose)):
        raise ValueError('当前位姿无效')
    path = Path(path).resolve(strict=True)
    with _locked_waypoints(backup_dir):
        previous = path.read_bytes()
        updated = _replace_pose(previous.decode('utf-8'), name, pose)
        with NamedTemporaryFile(mode='wb', dir=path.parent, delete=False) as output:
            temporary_path = Path(output.name)
            try:
                os.fchmod(output.fileno(), stat.S_IMODE(path.stat().st_mode))
                output.write(updated.encode('utf-8'))
                output.flush()
                os.fsync(output.fileno())
                if path.read_bytes() != previous:
                    raise ValueError('航点配置刚被其他程序修改，请重新输入编号')
                os.replace(temporary_path, path)
            finally:
                temporary_path.unlink(missing_ok=True)


def _read_pose(node, buffer):
    requested_at = node.get_clock().now().nanoseconds
    deadline = time.monotonic() + 3.0
    while rclpy.ok() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        try:
            transform = buffer.lookup_transform('map', 'base_footprint', Time())
        except TransformException:
            continue
        stamp = Time.from_msg(transform.header.stamp)
        age = (node.get_clock().now() - stamp).nanoseconds
        if stamp.nanoseconds <= requested_at or age < -2_000_000_000:
            continue
        p = transform.transform.translation
        q = transform.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return p.x, p.y, yaw
    return None


def main():
    parser = argparse.ArgumentParser(description='按编号更新升级版选拔赛航点的位置和朝向')
    parser.add_argument('--list', action='store_true', help='查看这 8 个航点的已保存坐标')
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    try:
        mission = load_config('mission.yaml')['mission_orchestrator']['ros__parameters']
        path = config_path(mission.get('waypoints_file', 'waypoints.yaml')).resolve(strict=True)
        saved = load_config(str(path))['waypoints']
        for name, _ in WAYPOINTS.values():
            pose = saved[name]
            if not all(isinstance(pose[field], (int, float))
                       and math.isfinite(pose[field]) for field in _POSE_FIELDS):
                raise ValueError(f'航点 {name} 的位置或朝向无效')
    except (OSError, TypeError, KeyError, ValueError, yaml.YAMLError) as error:
        print(f'读取航点配置失败：{error}', file=sys.stderr)
        return 1

    print(f'航点文件 {path}')
    for number, (name, label) in WAYPOINTS.items():
        pose = saved[name]
        print(f'{number}  {label}  ({name})  '
              f'X={pose["x"]:.3f} m  Y={pose["y"]:.3f} m  '
              f'朝向={math.degrees(pose["yaw"]):.1f}°')
    if args.list:
        return 0

    backup_dir = Path.home() / 'ros2_upgrade_ws' / 'waypoint_backups'
    try:
        backup = _backup_waypoints(path, backup_dir)
    except OSError as error:
        print(f'启动备份失败（{error}）', file=sys.stderr)
        return 1
    print(f'启动备份已保存 {backup}')
    rclpy.init()
    node = rclpy.create_node('brics_upgrade_waypoint_editor')
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    try:
        while rclpy.ok():
            choice = input('停稳并对准车头后，输入编号保存，q 退出 > ').strip().lower()
            if choice == 'q':
                break
            try:
                name, label = WAYPOINTS[int(choice)]
            except (ValueError, KeyError):
                print('请输入 1 到 8，或 q 退出')
                continue
            pose = _read_pose(node, buffer)
            if pose is None:
                print('未收到有效的地图位姿，请确认导航和 AMCL 正在运行，再输入编号')
                continue
            try:
                update_waypoint(path, name, pose, backup_dir)
            except (OSError, ValueError, yaml.YAMLError) as error:
                print(f'保存 {label} 失败：{error}', file=sys.stderr)
                continue
            x, y, yaw = pose
            print(f'已保存 {choice} {label}  X={x:.6f} m  Y={y:.6f} m  '
                  f'朝向={math.degrees(yaw):.1f}°')
    except (EOFError, KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        listener.unregister()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
