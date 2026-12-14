#!/usr/bin/env python3
"""车上的预赛操作台。无参数打开菜单，help 查看命令。"""

import argparse
import fcntl
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
from contextlib import contextmanager
from datetime import datetime


ROBOT_HOME = Path.home()
RUNS = ROBOT_HOME / 'brics_runs'
CURRENT = RUNS / 'latest.json'
DEFAULT_MAP = ROBOT_HOME / 'ros2_ws/src/xflz_eai_car1/brics/maps/brics_field.yaml'
START_POSE = (.013, -.050, 0.)
PACKAGE = 'car1_brics_task_upgrade'


def process_start(pid):
    """Linux process identity. A PID on its own can be reused between runs."""
    try:
        fields = Path(f'/proc/{pid}/stat').read_text().rsplit(')', 1)[1].split()
    except FileNotFoundError:
        return None
    return fields[19] if fields[0] != 'Z' else None


def latest_run():
    try:
        return json.loads(CURRENT.read_text())
    except FileNotFoundError:
        return None


def running(run):
    return run is not None and process_start(run['pid']) == run['started']


def ros_environment():
    if os.environ.get('BRICS_COMPETITION_ENV') == '1':
        return
    os.environ.setdefault('ROS_DOMAIN_ID', '42')
    os.environ.setdefault('ROS_LOCALHOST_ONLY', '0')
    # 默认启用 SHM + UDPv4 单播 XML（禁用 Wi-Fi 组播，支持远端 RViz 且不打满 CPU；
    # 纯赛场模式仍可用 ROS_LOCALHOST_ONLY=1 覆盖）。
    unicast_profile = ROBOT_HOME / 'fastdds_unicast.xml'
    if unicast_profile.is_file():
        os.environ.setdefault('FASTRTPS_DEFAULT_PROFILES_FILE', str(unicast_profile))
    setup = (
        Path('/opt/ros/humble/setup.bash'),
        ROBOT_HOME / 'ros2_ws/install/local_setup.bash',
        ROBOT_HOME / 'ros2_upgrade_ws/install/local_setup.bash',
    )
    if any(not path.is_file() for path in setup):
        raise RuntimeError('请在小车上运行此脚本，未找到车载 ROS 工作区。')
    os.execvp('bash', [
        'bash', '-c',
        'source "$1" && source "$2" && source "$3" || exit 1\n'
        'shift 3\nexport BRICS_COMPETITION_ENV=1 PYTHONUNBUFFERED=1\nexec /usr/bin/python3 "$@"',
        'brics-competition', *map(str, setup), str(Path(__file__).resolve()), *sys.argv[1:],
    ])


@contextmanager
def operation_lock():
    RUNS.mkdir(parents=True, exist_ok=True)
    with (RUNS / '.operation.lock').open('a') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise RuntimeError('另一个比赛操作正在执行，请稍候。') from exc
        yield


@contextmanager
def robot_node():
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.signals import SignalHandlerOptions

    context = rclpy.Context()
    rclpy.init(args=[], context=context, signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('brics_competition_operator', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    try:
        yield node
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown(context=context)


def trigger(node, action, wait=2., timeout=4.):
    from std_srvs.srv import Trigger

    client = node.create_client(Trigger, f'/pickup_upgrade/{action}')
    try:
        if not client.wait_for_service(timeout_sec=wait):
            return None
        future = client.call_async(Trigger.Request())
        node.executor.spin_until_future_complete(future, timeout_sec=timeout)
        if not future.done():
            future.cancel()
            raise RuntimeError(f'{action} 服务响应超时，请查看状态和日志。')
        return future.result()
    finally:
        node.destroy_client(client)


def _ros_node_processes():
    """返回仍在运行的 ROS 节点/launch 命令行（排除 ros2 daemon 和本脚本）。"""
    try:
        output = subprocess.run(
            ['ps', '-eo', 'pid=,args='], capture_output=True, text=True,
            check=False, timeout=5).stdout
    except (OSError, subprocess.SubprocessError):
        return []
    me = os.getpid()
    found = []
    for line in output.splitlines():
        pid_text, _, args = line.strip().partition(' ')
        if not pid_text.isdigit() or int(pid_text) == me:
            continue
        if 'ros2cli.daemon.daemonize' in args or 'ros2-daemon' in args:
            continue
        if ('/opt/ros/humble/lib/' in args
                or '/ros2_ws/install/' in args
                or '/ros2_upgrade_ws/install/' in args
                or 'ros2 launch' in args):
            found.append(args)
    return found


def clean_transport():
    """清理 FastRTPS 共享内存残留（仅在无 ROS 节点运行时）。

    被 kill 的启动会在 /dev/shm 留下 fastrtps_* 文件，新节点的 DDS 服务调用会
    随机超时（change_state/get_state/is_active 响应发不出去），表现为 Nav2
    激活卡在不同 lifecycle 节点、costmap 丢雷达。清掉后再启动即可恢复。
    """
    if _ros_node_processes():
        print('检测到 ROS 节点仍在运行，跳过 FastRTPS 共享内存清理。')
        return
    try:
        subprocess.run(['ros2', 'daemon', 'stop'], capture_output=True,
                       check=False, timeout=8)
    except subprocess.SubprocessError:
        pass
    removed = 0
    for pattern in ('fastrtps_*', 'sem.fastrtps_*'):
        for path in Path('/dev/shm').glob(pattern):
            try:
                path.unlink()
                removed += 1
            except OSError:
                pass
    if removed:
        print(f'已清理 FastRTPS 共享内存残留 {removed} 个。')


def boot(map_path):
    run = latest_run()
    if running(run):
        print(f'比赛系统已启动。日志 {run["log"]}')
        return run
    if not map_path.is_file():
        raise RuntimeError(f'地图文件不存在 {map_path}')
    clean_transport()
    folder = Path(tempfile.mkdtemp(prefix=datetime.now().strftime('%Y%m%d-%H%M%S-'), dir=RUNS))
    logfile = folder / 'competition.log'
    command = [
        'ros2', 'launch', PACKAGE, 'pickup.launch.py',
        'start_stack:=true', f'map_file:={map_path}',
    ]
    with logfile.open('ab', buffering=0) as output:
        output.write(f'{datetime.now().isoformat(timespec="seconds")} {command}\n'.encode())
        launch = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=output,
                                  stderr=subprocess.STDOUT, start_new_session=True)
    started = process_start(launch.pid)
    if started is None:
        raise RuntimeError(f'比赛系统启动失败，查看日志 {logfile}')
    run = {'pid': launch.pid, 'started': started, 'log': str(logfile)}
    temporary = folder / 'latest.json'
    temporary.write_text(json.dumps(run), encoding='utf-8')
    temporary.replace(CURRENT)
    print(f'比赛系统正在启动。日志 {logfile}')
    return run


def wait_ready(node, run):
    deadline = time.monotonic() + 90.
    previous = None
    while time.monotonic() < deadline:
        if run and not running(run):
            raise RuntimeError(f'比赛系统已退出，查看日志 {run["log"]}')
        response = trigger(node, 'check', wait=1.)
        if response is None:
            continue
        if response.success:
            return
        if not response.message.startswith('IDLE'):
            raise RuntimeError(f'任务当前状态 {response.message}')
        if response.message != previous:
            print(response.message)
            previous = response.message
        time.sleep(.5)
    raise RuntimeError('比赛系统 90 秒内未就绪，请查看日志。')


def start(node, map_path):
    response = trigger(node, 'check', wait=1.)
    run = latest_run()
    if not running(run):
        run = boot(map_path) if response is None else None
    wait_ready(node, run)
    response = trigger(node, 'start')
    if response is None or not response.success:
        raise RuntimeError(response.message if response is not None else '发车服务不可用。')
    print('已发车。用菜单 5 查看实时日志，菜单 4 结束。')


def localize(node, pose):
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from rclpy.qos import qos_profile_sensor_data

    status = trigger(node, 'check')
    if status is None or not status.message.startswith('IDLE'):
        raise RuntimeError('请在比赛系统启动、任务待命且小车已停稳时重定位。')
    if not all(math.isfinite(value) for value in pose):
        raise RuntimeError('重定位坐标必须是有限数字。')

    x, y, yaw = pose
    publisher = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
    received = []
    subscription = node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose',
                                            received.append, qos_profile_sensor_data)
    try:
        deadline = time.monotonic() + 6.
        while publisher.get_subscription_count() == 0:
            if time.monotonic() >= deadline:
                raise RuntimeError('AMCL 未订阅初始位姿，请查看启动日志。')
            node.executor.spin_once(timeout_sec=.1)
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.orientation.z = math.sin(yaw / 2.)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.)
        msg.pose.covariance[0] = msg.pose.covariance[7] = .04
        msg.pose.covariance[35] = math.radians(10.) ** 2
        received.clear()
        publisher.publish(msg)
        deadline = time.monotonic() + 6.
        while time.monotonic() < deadline:
            node.executor.spin_once(timeout_sec=.2)
            if not received:
                continue
            sample = received.pop()
            stamp = sample.header.stamp
            request_stamp = msg.header.stamp
            sample_time = stamp.sec + stamp.nanosec * 1e-9
            request_time = request_stamp.sec + request_stamp.nanosec * 1e-9
            if sample_time < request_time - 0.5:
                continue
            estimate = sample.pose.pose
            q = estimate.orientation
            estimated_yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
            distance = math.hypot(estimate.position.x - x, estimate.position.y - y)
            if distance < .30 and abs(math.remainder(estimated_yaw - yaw, math.tau)) < .50:
                print(f'已收到定位回报 x={estimate.position.x:.3f} y={estimate.position.y:.3f} '
                      f'yaw={estimated_yaw:.3f} rad')
                return
        raise RuntimeError('已发出重定位指令，暂未收到匹配的定位回报。')
    finally:
        node.destroy_subscription(subscription)
        node.destroy_publisher(publisher)


def end(node):
    run = latest_run()
    if not running(run):
        print('没有由本脚本启动且仍在运行的比赛系统。')
        return
    try:
        response = trigger(node, 'stop', wait=1.)
        if response and response.success:
            print('任务已收到停止指令，正在关闭比赛系统。')
    except RuntimeError as exc:
        print(str(exc), file=sys.stderr)
    if running(run):
        os.kill(run['pid'], signal.SIGINT)
    deadline = time.monotonic() + 20.
    while running(run) and time.monotonic() < deadline:
        time.sleep(.2)
    if running(run):
        raise RuntimeError(f'比赛系统仍在关闭，查看日志 {run["log"]}')
    print(f'比赛系统已结束。完整日志 {run["log"]}')


def logs():
    run = latest_run()
    if run is None:
        raise RuntimeError('还没有比赛日志。')
    print(f'实时日志 {run["log"]}。Ctrl+C 退出查看。', flush=True)
    subprocess.run(['tail', '-n', '100', '-F', '--', run['log']], check=False)


def status(node):
    response = trigger(node, 'check')
    print(response.message if response is not None else '比赛状态服务暂未上线。')
    run = latest_run()
    if run:
        print(f'日志 {run["log"]}')


def execute(action, map_path, pose):
    if action == 'logs':
        logs()
        return
    if action == 'status':
        with robot_node() as node:
            status(node)
        return
    with operation_lock():
        if action == 'boot':
            boot(map_path)
            return
        with robot_node() as node:
            if action == 'start':
                start(node, map_path)
            elif action == 'localize':
                localize(node, pose)
            elif action == 'end':
                end(node)


def menu(map_path):
    actions = {'1': 'boot', '2': 'localize', '3': 'start', '4': 'end',
               '5': 'logs', '6': 'status'}
    while True:
        print('\n1 启动系统   2 重定位到起点   3 发车   4 结束比赛')
        print('5 实时详细日志   6 查看状态   0 退出菜单')
        try:
            choice = input('选择操作 > ').strip()
        except (EOFError, KeyboardInterrupt):
            return
        if choice == '0':
            return
        if choice not in actions:
            continue
        try:
            execute(actions[choice], map_path, START_POSE)
        except (OSError, RuntimeError) as exc:
            print(str(exc), file=sys.stderr)
        except KeyboardInterrupt:
            pass


def main():
    parser = argparse.ArgumentParser(description='BRICS 预赛操作台')
    parser.add_argument('--map', type=Path, default=DEFAULT_MAP, help='导航地图 YAML')
    actions = parser.add_subparsers(dest='action')
    for name, description in (
        ('boot', '启动系统并等待发车'), ('start', '系统就绪后发车'),
        ('end', '停止任务并关闭本脚本启动的系统'), ('logs', '看实时完整日志'),
        ('status', '查看比赛状态'),
    ):
        actions.add_parser(name, help=description)
    localization = actions.add_parser('localize', help='重定位到起点，或输入 x y yaw')
    localization.add_argument('pose', metavar='COORD', nargs='*', type=float,
                              help='三个值 x y yaw，单位米、弧度')
    args = parser.parse_args()
    pose = getattr(args, 'pose', None) or START_POSE
    if len(pose) != 3:
        parser.error('重定位需要三个坐标 x y yaw，省略时使用停车区起点。')
    try:
        ros_environment()
        map_path = args.map.expanduser().resolve()
        if args.action is None:
            menu(map_path)
        else:
            execute(args.action, map_path, pose)
    except (OSError, RuntimeError) as exc:
        print(str(exc), file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        return 130
    return 0


if __name__ == '__main__':
    sys.exit(main())
