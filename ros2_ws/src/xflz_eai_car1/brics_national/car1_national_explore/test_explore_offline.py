"""离线 ExploreSkill FSM 逻辑测试（不起 ROS/硬件；mock odom + 检出）。

验证：检出→暂停→回调、resume→沿边推进、走完一圈→FINISHED。
运行：python3 test/test_explore_offline.py（在包目录下）
"""
import sys
import os
import math
import types

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.join(HERE, '..')
sys.path.insert(0, PKG)

from car1_national_explore.explore import ExploreSkill  # noqa: E402


class FakeNode:
    def get_logger(self):
        class L:
            def info(self, m):
                print('LOG:', m)
            def warn(self, m):
                print('WARN:', m)
        return L()


class FakeOdom:
    def __init__(self, pos):
        self.pos = pos
        # 模拟 nav_msgs/Odometry：msg.pose.pose.{position, orientation}
        self.pose = types.SimpleNamespace(pose=types.SimpleNamespace(
            position=types.SimpleNamespace(x=self.pos[0], y=self.pos[1]),
            orientation=types.SimpleNamespace(
                w=math.cos(self.pos[2] / 2.0),
                z=math.sin(self.pos[2] / 2.0),
                x=0.0, y=0.0)))


def main():
    node = FakeNode()
    s = ExploreSkill(node)
    s.configure(vx_max=0.1, wz_max=0.6, max_targets=3, loops_reverse=True)
    s.set_path(0.0, 0.0, 1.8, 1.35, 0.0)
    print('edges:', s._edges)
    assert len(s._edges) == 4, s._edges

    # 1) detect -> pause -> callback
    calls = []
    s.detect_cb = lambda d: calls.append(d)
    s.set_detector(lambda: {'id': 'it1', 'x': 0.2, 'y': 0.0, 'z': 0.3})
    s.update_odom(FakeOdom((0.0, 0.0, 0.0)))
    s.tick()
    assert s.state == 'PAUSED_TARGET', s.state
    assert s._targets == ['it1']
    assert calls == [{'id': 'it1', 'x': 0.2, 'y': 0.0, 'z': 0.3}]
    print('PASS: detect -> pause -> callback')

    # 2) resume -> advance to edge 1
    s.set_detector(lambda: None)
    s.resume()
    s.update_odom(FakeOdom((1.8, 0.0, 0.0)))
    s.tick()
    assert s._edge_idx == 1, s._edge_idx
    print('PASS: resume -> edge advance to 1')

    # 3) walk whole loop -> loops_reverse => REVERSE (edges reversed, index reset)
    s.set_detector(lambda: None)
    s.update_odom(FakeOdom((1.8, 1.35, 0.0)))
    s.tick()
    assert s._edge_idx == 2
    s.update_odom(FakeOdom((0.0, 1.35, 0.0)))
    s.tick()
    assert s._edge_idx == 3
    s.update_odom(FakeOdom((0.0, 0.0, 0.0)))
    s.tick()
    # 走完一圈但 still MOVING（loops_reverse 反向再绕，edge_idx 回 0）
    assert s.state == 'MOVING_EDGE', s.state
    assert s._edge_idx == 0
    print('PASS: full loop -> reverse (MOVING_EDGE, edge 0)')

    # 4) loops_reverse=False 走完一圈 -> FINISHED
    s3 = ExploreSkill(node)
    s3.configure(max_targets=3, loops_reverse=False)
    s3.set_path(0, 0, 1.8, 1.35, 0.0)
    s3.set_detector(lambda: None)
    for tp in [(1.8, 0.0, 0.0), (1.8, 1.35, 0.0), (0.0, 1.35, 0.0), (0.0, 0.0, 0.0)]:
        s3.update_odom(FakeOdom(tp))
        s3.tick()
    assert s3.state == 'FINISHED', s3.state
    print('PASS: loops_reverse=False -> FINISHED after one loop')

    # 5) delivered 去重：同一 id 不再重复 pause
    s2 = ExploreSkill(node)
    s2.configure(max_targets=3, loops_reverse=True)
    s2.set_path(0, 0, 1.8, 1.35, 0.0)
    s2.set_detector(lambda: {'id': 'a'})
    s2.update_odom(FakeOdom((0.0, 0.0, 0.0)))
    s2.tick()
    assert s2.state == 'PAUSED_TARGET'
    s2.set_detector(lambda: {'id': 'a'})   # 同 id 再检
    s2.resume()
    s2.tick()                                # 应继续走（去重），不入 PAUSED
    assert s2.state == 'MOVING_EDGE', s2.state
    print('PASS: delivered dedup works')

    print('\nALL EXPLORE OFFLINE TESTS PASSED')


if __name__ == '__main__':
    main()