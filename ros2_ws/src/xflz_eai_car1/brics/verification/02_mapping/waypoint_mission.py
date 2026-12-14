#!/usr/bin/env python3
"""顺序访问 waypoints, 每点执行任务钩子

用法:
    # 前置: 导航栈已启动, AMCL 已初始定位
    # 依次跑 waypoints.yaml 里定义的所有点:
    python3 waypoint_mission.py

    # 只跑指定几个点 (顺序按命令行):
    python3 waypoint_mission.py parking pickup_1 warehouse_A

    # 试运行 (只导航, 不执行任务钩子):
    python3 waypoint_mission.py --dry-run

任务钩子:
    每个 waypoint 的 `task` 字段决定到达后调用哪个函数, 例如:
      task: pickup       -> TASK_HANDLERS['pickup'](node, name, wp)
      task: drop         -> TASK_HANDLERS['drop'](node, name, wp)
    未指定 task 时只导航不执行任何钩子.
    在下方 TASK_HANDLERS 里注册你自己的处理函数即可.
"""
import argparse
import math
import sys
import time
from pathlib import Path

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from car1_servo_controller_msgs.msg import ServosPosition, ServoPosition

WAYPOINTS_FILE = Path(__file__).parent / 'waypoints.yaml'
ARM_POSES_FILE = Path(__file__).parent / 'arm_poses.yaml'


# ============================================================
# 辅助函数: 发送机械臂姿态
# ============================================================

def load_arm_poses():
    """加载机械臂姿态配置"""
    if not ARM_POSES_FILE.exists():
        return {}
    return yaml.safe_load(ARM_POSES_FILE.read_text()) or {}


def send_arm_pose(navigator, pose_name, arm_poses):
    """发送机械臂到指定姿态"""
    if pose_name not in arm_poses:
        print(f"    [!] arm_poses.yaml 里没有定义 '{pose_name}' 姿态")
        return False

    pose_config = arm_poses[pose_name]
    positions = pose_config.get('positions', {})
    duration = pose_config.get('duration', 1.5)

    msg = ServosPosition()
    msg.duration = float(duration)
    msg.position_unit = 'pulse'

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

    # 创建临时发布器
    pub = navigator.create_publisher(ServosPosition, '/servo_controller', 10)
    time.sleep(0.2)  # 等待发布器建立

    # 多次发送提高成功率
    for _ in range(5):
        pub.publish(msg)
        time.sleep(0.1)

    print(f"    [arm] 移动到 {pose_name} 姿态 (duration={duration}s)")
    time.sleep(duration + 0.5)  # 等待机械臂移动完成

    navigator.destroy_publisher(pub)
    return True


# ============================================================
# 任务钩子: 在这里注册每个 task 名对应的处理函数
# 函数签名: def handler(navigator, name: str, wp: dict) -> bool
#   返回 True 表示任务成功, False 表示失败 (可选择跳过后续或中止)
# ============================================================

def task_noop(navigator, name, wp):
    print(f"    [task=none] 到达 {name}, 无任务, 继续")
    return True


def task_wait(navigator, name, wp):
    """占位任务: 停 3 秒, 用于演示"""
    seconds = wp.get('duration', 3.0)
    print(f"    [task=wait] 到达 {name}, 停留 {seconds}s")
    time.sleep(seconds)
    return True


def task_pickup(navigator, name, wp):
    """抓取任务: observe 识别方块 → pickup 抓取 → 收回"""
    arm_poses = load_arm_poses()
    print(f"    [task=pickup] 在 {name} 执行抓取流程")

    # 1. 移到观察姿态（识别方块）
    if not send_arm_pose(navigator, 'observe', arm_poses):
        return False
    # TODO: 视觉识别方块位置

    # 2. 移到抓取姿态
    if not send_arm_pose(navigator, 'pickup', arm_poses):
        return False
    # TODO: IK + 夹爪闭合

    # 3. 收起到导航姿态
    send_arm_pose(navigator, 'navigation', arm_poses)

    return True


def task_deliver(navigator, name, wp):
    """投放任务: observe 识别仓库标识牌 → drop 投放 → 收回"""
    arm_poses = load_arm_poses()
    print(f"    [task=deliver] 在 {name} 执行投放流程")

    # 1. 移到观察姿态（识别仓库标识牌, 判断类别匹配）
    if not send_arm_pose(navigator, 'observe', arm_poses):
        return False
    # TODO: OCR 识别仓库标识牌, 确认类别匹配

    # 2. 移到投放姿态
    if not send_arm_pose(navigator, 'drop', arm_poses):
        return False
    # TODO: 夹爪松开投放

    # 3. 收起到导航姿态
    send_arm_pose(navigator, 'navigation', arm_poses)

    return True


def task_finish(navigator, name, wp):
    """收尾任务: 所有任务完成后的停止点, 机械臂收回 + 语音播报"""
    arm_poses = load_arm_poses()
    print(f"    [task=finish] 在 {name} 执行收尾")

    # 1. 机械臂收回导航姿态
    send_arm_pose(navigator, 'navigation', arm_poses)

    # 2. TODO: 语音播报任务完成情况（调 /interaction/tts/speak）
    print(f"    [task=finish] TODO: 语音播报任务完成")
    time.sleep(2.0)

    return True


TASK_HANDLERS = {
    'none': task_noop,
    'wait': task_wait,
    'pickup': task_pickup,
    'deliver': task_deliver,
    'finish': task_finish,
}


# ============================================================
# Mission 主逻辑
# ============================================================

def load_waypoints():
    if not WAYPOINTS_FILE.exists():
        raise FileNotFoundError(f"未找到 {WAYPOINTS_FILE}, 请先用 record_waypoint.py 采集")
    data = yaml.safe_load(WAYPOINTS_FILE.read_text()) or {}
    wps = data.get('waypoints') or {}
    if not wps:
        print(f"[!] waypoints.yaml 为空, 请先用 record_waypoint.py 采集")
        return {}
    return wps


def make_pose(navigator, x, y, yaw):
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.header.stamp = navigator.get_clock().now().to_msg()
    p.pose.position.x = float(x)
    p.pose.position.y = float(y)
    p.pose.orientation.z = math.sin(yaw / 2.0)
    p.pose.orientation.w = math.cos(yaw / 2.0)
    return p


def go_to(navigator, name, wp, timeout_sec=90.0):
    """导航到单个 waypoint, 阻塞直到到达/失败/超时"""
    pose = make_pose(navigator, wp['x'], wp['y'], wp['yaw'])
    print(f"[{name}] 导航到 x={wp['x']:.3f} y={wp['y']:.3f} yaw={wp['yaw']:.3f}")
    navigator.goToPose(pose)

    start = time.time()
    last_print = 0.0
    while not navigator.isTaskComplete():
        if time.time() - start > timeout_sec:
            print(f"    [!] 导航超时 ({timeout_sec}s), 取消")
            navigator.cancelTask()
            return False
        fb = navigator.getFeedback()
        if fb is not None and time.time() - last_print > 2.0:
            eta = fb.estimated_time_remaining.sec if fb.estimated_time_remaining else '?'
            print(f"    剩余距离 {fb.distance_remaining:.2f}m  ETA {eta}s")
            last_print = time.time()
        time.sleep(0.1)

    result = navigator.getResult()
    if result == TaskResult.SUCCEEDED:
        print(f"    [OK] 到达 {name}")
        return True
    print(f"    [X] 导航失败: {result}")
    return False


def run_mission(waypoints_order, wps, dry_run=False, continue_on_fail=False):
    rclpy.init()
    navigator = BasicNavigator()
    print("等待 Nav2 就绪...")
    navigator.waitUntilNav2Active(localizer='amcl')
    print("Nav2 就绪.\n")

    ok, failed = 0, []
    try:
        for i, name in enumerate(waypoints_order, 1):
            wp = wps[name]
            print(f"--- ({i}/{len(waypoints_order)}) {name} ---")
            if not go_to(navigator, name, wp):
                failed.append(name)
                if continue_on_fail:
                    continue
                print(">>> 中止 mission")
                break

            if dry_run:
                print("    [dry-run] 跳过任务钩子")
                ok += 1
                continue

            task_name = (wp.get('task') or '').strip() or 'none'
            handler = TASK_HANDLERS.get(task_name)
            if handler is None:
                print(f"    [!] 未知任务 '{task_name}', 跳过 (可用: {list(TASK_HANDLERS)})")
                failed.append(name)
                if not continue_on_fail:
                    break
                continue

            if handler(navigator, name, wp):
                ok += 1
            else:
                failed.append(name)
                if not continue_on_fail:
                    print(">>> 任务失败, 中止 mission")
                    break
    finally:
        # 注意: 不要调用 navigator.lifecycleShutdown()。
        # 它会向 lifecycle_manager 发 SHUTDOWN, 把整个 Nav2 关掉,
        # 导致后续再次运行本脚本时 waitUntilNav2Active() 无法恢复
        # (节点停在 SHUTDOWN 态, "等待 Nav2 就绪" 卡死)。
        # 需要停止 Nav2 时直接 Ctrl+C 关 launch 即可。
        rclpy.shutdown()

    print(f"\n结果: 成功 {ok}/{len(waypoints_order)}", end='')
    if failed:
        print(f", 失败: {failed}")
    else:
        print()


def main():
    p = argparse.ArgumentParser()
    p.add_argument('names', nargs='*', help='要访问的 waypoint 名 (省略=全部)')
    p.add_argument('--dry-run', action='store_true', help='只导航, 不执行任务钩子')
    p.add_argument('--continue-on-fail', action='store_true', help='单点失败后继续下一个')
    p.add_argument('--list', action='store_true', help='列出可用 waypoint 后退出')
    args = p.parse_args()

    wps = load_waypoints()
    if args.list:
        for name, wp in wps.items():
            print(f"  {name:<15} x={wp['x']:.3f} y={wp['y']:.3f} yaw={wp['yaw']:.3f} task={wp.get('task','')}")
        return 0

    order = args.names if args.names else list(wps.keys())
    missing = [n for n in order if n not in wps]
    if missing:
        print(f"[X] 未定义的 waypoint: {missing}")
        return 1

    run_mission(order, wps,
                dry_run=args.dry_run,
                continue_on_fail=args.continue_on_fail)
    return 0


if __name__ == '__main__':
    sys.exit(main() or 0)
