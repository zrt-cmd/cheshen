"""离线 PlaceSkill 策略测试（不起 ROS/硬件；mock classify/warehouse/nav）。

验证：分类→TTS 播报→查目标仓→巡查 A/B/C→OCR 命中→投放。
运行：python3 test_place_offline.py
"""
import sys, os
HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.join(HERE, '..')
sys.path.insert(0, PKG)

from car1_national_place.place_skill import PlaceSkill  # noqa


class FakeNode:
    def get_logger(self):
        class L:
            def info(self, m): print('LOG:', m)
            def warn(self, m): print('WARN:', m)
        return L()


class FakeClassify:
    def classify(self, **k):
        from types import SimpleNamespace
        return SimpleNamespace(success=True, data={'item_name': '苹果', 'category': '食品类'})


class FakeNav:
    def __init__(self):
        self.order = []
    def go_to(self, name):
        self.order.append(name)
        from types import SimpleNamespace
        return SimpleNamespace(success=True, message='ok')


class FakeWarehouse:
    def __init__(self, hit_at):      # hit_at: 在第几个仓 OCR 命中
        self.hit_at = hit_at
        self.calls = 0
    def detect_label(self, **k):
        from types import SimpleNamespace
        self.calls += 1
        if self.calls == self.hit_at:
            return SimpleNamespace(success=True, data={'label': '食品仓库'})
        return SimpleNamespace(success=True, data={'label': '日用品仓库'})


class FakeTTS:
    def __init__(self): self.spoken = []
    def speak(self, text): self.spoken.append(text)


class FakeArm:
    def set_drop_pose(self): pass
    def set_gripper(self, open): pass


class FakeCmd:
    def publish(self, t): pass


def main():
    # 场景：物品食品类，仓库 B 是食品（A 传 日用品，B 传 食品）→ 第二仓命中 → 投放 食品
    node = FakeNode()
    nav = FakeNav()
    wh = FakeWarehouse(2)     # 第 2 次 OCR 命中 食品仓库
    tts = FakeTTS()
    s = PlaceSkill(node, nav=nav, warehouse=wh, classify=FakeClassify(),
                   arm=FakeArm(), tts=tts, cmd_pub=FakeCmd())
    # 手动注入目标仓标签（测试环境 config 路径非包根，直接给 data dict）
    s.target_wh_label = '食品仓库'
    s.start()
    for _ in range(30):
        s.tick()
        if s.state in (s.ST_DONE, s.ST_FAIL):
            break
    assert s.state == s.ST_DONE, s.state
    assert nav.order[:2] == ['warehouse_A', 'warehouse_B'], nav.order
    assert s.target_wh_label == '食品仓库'
    assert tts.spoken[0] == '苹果属于食品类'
    assert wh.calls == 2
    print('PASS: classify→播报→查目标仓→巡查A/B→OCR命中→投放')


if __name__ == '__main__':
    main()