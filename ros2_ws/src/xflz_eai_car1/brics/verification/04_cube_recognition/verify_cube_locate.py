#!/usr/bin/env python3
"""独立验证 CubeLocateSkill 的 opencv 后端（OpenCVColorLocator）—— 从真实相机画面找白色方块。

流程（对齐需求）：
    真实相机 RGB + depth → OpenCV 找最大白色连通域 → 求方块中心像素
        → 在中心像素读深度 → 换算成相对小车的 (x, y, z)

用法（板子上相机话题在发）：
    source /opt/ros/humble/setup.bash && source ~/ros2_ws/install/setup.bash
    python3 verify_cube_locate.py --live

可选参数（覆盖 locator 默认，便于现场按光线调阈值）：
  --wh_lo   20    白块亮度下限(HSV-V, 0-255)
  --wh_hi   255   白块亮度上限
  --dark_max 80   夜间兜底：低亮度低饱和的"白色"上限
  --sat_max 120   白色判定饱和度上限（< 此值视为"白/灰")
  --min_area 400  最小白块面积(px)
  --fpx 370.0     焦距(像素)
  --base_x_cam 0.0  相机相对 base_link 高度(m)，正为上
  --base_z_cam 0.16 相机相对 base_link 前向偏移(m)
  --loop 120       检测次数（循环直到 Ctrl+C 或达到次数）
"""
import argparse
import json
import sys
import os


def main():
    ap = argparse.ArgumentParser(description='真机验证 opencv 白块定位后端')
    ap.add_argument('--live', action='store_true')
    ap.add_argument('--wh_lo', type=int, default=20)
    ap.add_argument('--wh_hi', type=int, default=255)
    ap.add_argument('--dark_max', type=int, default=80)
    ap.add_argument('--sat_max', type=int, default=120)
    ap.add_argument('--fpx', type=float, default=370.0)
    ap.add_argument('--base_x_cam', type=float, default=0.0)
    ap.add_argument('--base_z_cam', type=float, default=0.16)
    ap.add_argument('--min_area', type=int, default=400)
    ap.add_argument('--v_mean', type=float, default=80,
                    help='画面 V 均值阈值：低于则当"暗场景"用百分位找白块')
    ap.add_argument('--loop', type=int, default=0)
    args = ap.parse_args()

    if not args.live:
        ap.print_help()
        return

    import rclpy
    from rclpy.node import Node
    from car1_brics_task.skills.cube_skill import OpenCVColorLocator

    rclpy.init()
    node = Node('verify_cube_locate_live')
    loc = OpenCVColorLocator(
        node,
        f_px=args.fpx,
        base_x_cam=args.base_x_cam,
        base_z_cam=args.base_z_cam,
        min_area=args.min_area,
        wh_lo=args.wh_lo, wh_hi=args.wh_hi, dark_max=args.dark_max,
        sat_max=args.sat_max, v_mean=args.v_mean,
    )
    print('真机验证中：订阅相机 rgb+depth，从画面找白块。Ctrl+C 结束。')
    print('阈值: wh=(%d,%d) dark_max=%d sat_max=%d min_area=%d' % (
        args.wh_lo, args.wh_hi, args.dark_max, args.sat_max, args.min_area))
    n = 0
    try:
        while rclpy.ok():
            if args.loop and n >= args.loop:
                break
            rclpy.spin_once(node, timeout_sec=1.0)
            d = loc.detect()
            n += 1
            if d is None:
                print('[%d] (未检测到白块)'
                      % n)
            else:
                print('[%d] bbox=%s x=%.3f y=%.3f z=%.3f conf=%.2f' % (
                    n, [round(v, 1) for v in d['bbox']],
                    d['x'], d['y'], d['z'], d['confidence']))
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()