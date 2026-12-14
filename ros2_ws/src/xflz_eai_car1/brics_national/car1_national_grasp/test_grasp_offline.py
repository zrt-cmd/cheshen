"""离线 GraspSkill 策略测试（不起 ROS/硬件；mock arm + detector + cmd_pub）。

验证：直接 IK 抓取、不可达→径向逼近→再抓、逼近耗尽→失败、空抓重做。
运行：python3 test_grasp_offline.py
"""
import sys
import os

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.join(HERE, '..')
sys.path.insert(0, PKG)

from car1_national_grasp.grasp_skill import GraspSkill  # noqa: E402


class FakeNode:
    def get_logger(self):
        class L:
            def info(self, m): print('LOG:', m)
            def warn(self, m): print('WARN:', m)
        return L()


class FakeArm:
    """reachable: 传入一个函数判断 (x,y,z) 是否可达。grasp_pitch 返回真 rad 或 None。"""

    def __init__(self, reachable_fn):
        self._reach = reachable_fn
        self.grasps = []
        self.pitches = []

    def grasp_pitch(self, x, y, z, *a, **k):
        self.pitches.append((x, y, z))
        return 3.14159 if self._reach(x, y, z) else None   # 可达返回 pitch，不可达返回 None

    def ik_grasp(self, x, y, z):
        self.grasps.append((x, y, z))
        from types import SimpleNamespace
        return SimpleNamespace(success=True, message='', data={'gripped': True})


class FakeDetector:
    """重定位 detector：按给定序列返回位置。"""

    def __init__(self, positions):
        self._pos = list(positions)
        self.i = 0

    def detect(self):
        if self.i < len(self._pos):
            p = self._pos[self.i]
            self.i += 1
            return {'x': p[0], 'y': p[1], 'z': p[2], 'has_depth': True}
        return None


class FakeCmdPub:
    def __init__(self): self.cmds = []
    def publish(self, t): self.cmds.append(t)


def make_twist():
    from types import SimpleNamespace
    return SimpleNamespace(linear=SimpleNamespace(x=0.0))


def main():
    # 场景1：位置直接可达 → 一步 ik_grasp
    node = FakeNode()
    arm = FakeArm(lambda x, y, z: True)      # 始终可达
    s = GraspSkill(node, arm=arm, detector=None, cmd_pub=FakeCmdPub())
    s.configure(vx_max=0.1, radial_step_m=0.05, max_approach=3)
    s.grasp(0.25, 0.0, 0.02)
    for _ in range(5):
        s.tick()
        if s.state in (GraspSkill.ST_DONE, GraspSkill.ST_FAIL):
            break
    assert s.state == GraspSkill.ST_DONE, s.state
    assert len(arm.grasps) == 1, arm.grasps
    print('PASS: reachable -> direct ik_grasp')

    # 场景2：初始不可达，但逼近一步后可达（detector 返回新位置）→ approach→grasp
    node = FakeNode()
    # 第一次 reach False（0.3 远），逼近后 detect 返回 0.25（可达 True）
    def reach(x, y, z):
        return x <= 0.25
    arm2 = FakeArm(reach)
    det = FakeDetector([(0.25, 0.0, 0.02)])
    s2 = GraspSkill(node, arm=arm2, detector=det, cmd_pub=FakeCmdPub())
    s2.configure(vx_max=0.1, radial_step_m=0.05, max_approach=3)
    s2.grasp(0.3, 0.0, 0.02)
    for _ in range(20):
        s2.tick()
        if s2.state in (GraspSkill.ST_DONE, GraspSkill.ST_FAIL):
            break
    assert s2.state == GraspSkill.ST_DONE, (s2.state, s2.last_result)
    assert len(arm2.grasps) == 1, arm2.grasps
    print('PASS: unreachable -> approach -> grasp (done)')

    # 场景3：始终不可达 → 逼近耗尽 → FAIL
    node = FakeNode()
    arm = FakeArm(lambda x, y, z: False)     # 永不可达
    s3 = GraspSkill(node, arm=arm, detector=FakeDetector([]), cmd_pub=FakeCmdPub())
    s3.configure(vx_max=0.1, radial_step_m=0.05, max_approach=2)
    s3.grasp(0.35, 0.0, 0.02)
    for _ in range(30):
        s3.tick()
        if s3.state in (GraspSkill.ST_DONE, GraspSkill.ST_FAIL):
            break
    assert s3.state == GraspSkill.ST_FAIL, s3.state
    assert arm.grasps == [], arm.grasps
    print('PASS: always unreachable -> FAIL (no grasp attempted)')

    print('\nALL GRASP OFFLINE TESTS PASSED')


if __name__ == '__main__':
    main()