#!/usr/bin/env python3
"""Nav2 组监督器：定位就绪后拉起 Nav2，is_active 超时则只重启 Nav2 组。

用法: nav2_supervisor.py <marker_file>
  marker 内容: ready / failed（由本脚本写入，供 launch 判断后是否启动后续模块）
环境变量:
  NAV_BEHAVIOR_VELOCITY_TOPIC  behavior_server 的 cmd_vel 重映射（cmd_vel_nav/cmd_vel）
  NAV2_GROUP_ATTEMPTS          尝试次数，默认 2
  NAV2_LOC_TIMEOUT             等待定位 active 超时，默认 120s
  NAV2_READY_TIMEOUT           每次等待 Nav2 active 超时，默认 90s
"""
import os
import signal
import subprocess
import sys
import time

import rclpy
from rclpy.signals import SignalHandlerOptions
from std_srvs.srv import Trigger

MARKER = sys.argv[1] if len(sys.argv) > 1 else '/tmp/nav2_group_state'
BEHAVIOR_TOPIC = os.environ.get('NAV_BEHAVIOR_VELOCITY_TOPIC', 'cmd_vel_nav')
ATTEMPTS = int(os.environ.get('NAV2_GROUP_ATTEMPTS', '2'))
LOC_TIMEOUT = float(os.environ.get('NAV2_LOC_TIMEOUT', '120'))
READY_TIMEOUT = float(os.environ.get('NAV2_READY_TIMEOUT', '90'))

child = None
stopping = False


def write_marker(state):
    try:
        with open(MARKER, 'w') as f:
            f.write(state + '\n')
    except OSError as exc:
        print(f'[nav2-supervisor] 写 marker 失败: {exc}', flush=True)


def stop_child():
    global child
    if child is None or child.poll() is not None:
        child = None
        return
    print('[nav2-supervisor] 关闭 Nav2 组进程', flush=True)
    child.send_signal(signal.SIGINT)
    try:
        child.wait(timeout=15.0)
    except subprocess.TimeoutExpired:
        print('[nav2-supervisor] SIGINT 超时，SIGKILL', flush=True)
        child.kill()
        try:
            child.wait(timeout=5.0)
        except subprocess.TimeoutExpired:
            pass
    child = None


def on_signal(signum, frame):
    global stopping
    stopping = True
    stop_child()
    sys.exit(0)


def wait_active(node, service, timeout):
    client = node.create_client(Trigger, service)
    deadline = time.monotonic() + timeout
    try:
        while rclpy.ok() and not stopping and time.monotonic() < deadline:
            if client.wait_for_service(timeout_sec=2.0):
                future = client.call_async(Trigger.Request())
                rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
                result = future.result() if future.done() else None
                if result is not None and result.success:
                    return True
            time.sleep(1.0)
        return False
    finally:
        node.destroy_client(client)


def main():
    global child
    try:
        os.unlink(MARKER)
    except FileNotFoundError:
        pass

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)
    node = rclpy.create_node('nav2_group_supervisor')

    if not wait_active(node, '/lifecycle_manager_localization/is_active', LOC_TIMEOUT):
        print('[nav2-supervisor] 定位未 active，放弃 Nav2 组', flush=True)
        write_marker('failed')
        node.destroy_node()
        rclpy.shutdown()
        return 1

    print('[nav2-supervisor] 定位 active，开始拉起 Nav2 组', flush=True)
    for attempt in range(1, ATTEMPTS + 1):
        if stopping:
            break
        print(f'[nav2-supervisor] Nav2 组第 {attempt}/{ATTEMPTS} 次启动', flush=True)
        child = subprocess.Popen(
            ['ros2', 'launch', 'car1_navigation', 'navigation_base.launch.py',
             f'behavior_velocity_topic:={BEHAVIOR_TOPIC}'],
            stdin=subprocess.DEVNULL)
        if wait_active(node, '/lifecycle_manager_navigation/is_active', READY_TIMEOUT):
            print('[nav2-supervisor] Nav2 active', flush=True)
            write_marker('ready')
            # 继续托管 Nav2 组，收到 SIGINT 时转发关闭
            while rclpy.ok() and not stopping:
                if child.poll() is not None:
                    print(f'[nav2-supervisor] Nav2 组进程退出 code={child.returncode}', flush=True)
                    write_marker('failed')
                    node.destroy_node()
                    rclpy.shutdown()
                    return 1
                time.sleep(0.5)
            stop_child()
            node.destroy_node()
            rclpy.shutdown()
            return 0
        print(f'[nav2-supervisor] 第 {attempt} 次未 active，清理后重试', flush=True)
        stop_child()
        time.sleep(3.0)

    write_marker('failed')
    print('[nav2-supervisor] Nav2 组启动失败，停在待命', flush=True)
    node.destroy_node()
    rclpy.shutdown()
    return 1


if __name__ == '__main__':
    sys.exit(main())
