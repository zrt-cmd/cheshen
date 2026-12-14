"""国赛 PlaceSkill：逐件投放（拿一件投一件）—— TTS 播报 + 进仓前 OCR 识别 + waypoint 导航 A/B/C。

策略（国赛技术方案 §4.4）：
  输入：抓取成功（物品已被夹爪拿着）
  step0   摆导航/准备
  step1   CubeClassifySkill.classify() 得 item_name/category
  step2   TTS 播报「识别到 {item_name}，属于 {category}」
  step3   目标仓标签 = warehouse_labels category_to_warehouse[category]
  step4   仓库巡查（试错 A→B→C）：
            nav_skill.go_to(warehouse_X) → 臂摆 OCR 观察姿 → warehouse_skill.detect_label()
            匹配目标仓标签 → 命中 → 进入投；不匹配 → 下一仓
  step5   投放：arm.set_drop_pose() → arm.set_gripper(open=True) → 松爪
  step6   TTS「已放到 {仓名}」

状态机：IDLE → CLASSIFY/播报 → TO_WAREHOUSE(尝试 A/B/C) → OCR_VERIFY → PLACE → DONE/FAIL
"""
import time


class PlaceSkill:
    ST_IDLE = 'IDLE'
    ST_CLASSIFY = 'CLASSIFY'        # 分类 + TTS 播报
    ST_TO_WAREHOUSE = 'TO_WAREHOUSE'  # 导航到某仓库
    ST_OCR_VERIFY = 'OCR_VERIFY'    # 进仓前 OCR 识别验证
    ST_PLACE = 'PLACE'              # drop 投放
    ST_DONE = 'DONE'
    ST_FAIL = 'FAIL'

    _WH_ORDER = ['warehouse_A', 'warehouse_B', 'warehouse_C']

    def __init__(self, node, nav=None, warehouse=None, classify=None, arm=None, tts=None,
                 cmd_pub=None):
        self._node = node
        self.nav = nav
        self.warehouse = warehouse
        self.classify = classify
        self.arm = arm
        self.tts = tts
        self.cmd_pub = cmd_pub

        self.state = self.ST_IDLE
        self.last_result = None
        self.target = None            # 目标物品 (x,y,z)（抓取点，可提示臂）
        self.target_item = ''
        self.target_category = ''
        self.target_wh_label = ''      # 目标仓标签（食品仓库/...）
        self._wh_idx = 0               # 巡查到第几个仓
        self._nav_wait = 0.0
        self.status_cb = None

    # ---------- 启动 ----------
    def start(self, item_result=None, target=None):
        """触发投放。item_result = 抓取结果；target = 物品位（可选）。返回 True=已启动。"""
        if self.state != self.ST_IDLE:
            return False
        self.target = target
        self._wh_idx = 0
        self.target_item = ''
        self.target_category = ''
        self.target_wh_label = ''
        self.state = self.ST_CLASSIFY
        return True

    def tick(self):
        if self.state == self.ST_CLASSIFY:
            self._tick_classify()
        elif self.state == self.ST_TO_WAREHOUSE:
            self._tick_to_warehouse()
        elif self.state == self.ST_OCR_VERIFY:
            self._tick_ocr()
        elif self.state == self.ST_PLACE:
            self._tick_place()

    def _tick_classify(self):
        # 分类（无 classifier 时跳过播报内容为空）
        if self.classify is not None:
            res = self.classify.classify(wait_timeout=0.3)
            if getattr(res, 'message', '') == 'running':
                return
            if res.success:
                self.target_item = res.data.get('item_name', '物品')
                self.target_category = res.data.get('category', '')
        if not self.target_category:
            # 无法分类，仍尝试播报「识别到物品」
            item = self.target_item or '该'
            text = f'识别到{item}'
            if self.tts:
                self.tts.speak(text)
            self._log(text)
            self.state = self.ST_TO_WAREHOUSE
            return
        # OK 播报
        text = f'{self.target_item}属于{self.target_category}'
        if self.tts:
            self.tts.speak(text)
        self._log(text)
        # 查目标仓标签
        self.target_wh_label = self.warehouse_labels_target(self.target_category) if self.warehouse else ''
        self.state = self.ST_TO_WAREHOUSE
        self._wh_idx = 0

    def warehouse_labels_target(self, category):
        """从 category_to_warehouse 查目标仓标签。"""
        try:
            from .yaml_loader import load_config
            d = load_config('warehouse_labels.yaml')
            return d.get('category_to_warehouse', {}).get(category, '')
        except Exception:
            return ''

    # ---------- 导航 ==========
    def _tick_to_warehouse(self):
        if self._wh_idx >= len(self._WH_ORDER):
            self._log('3 仓均未匹配目标仓 → FAIL')
            self.state = self.ST_FAIL
            return
        name = self._WH_ORDER[self._wh_idx]
        if self.nav is not None:
            res = self.nav.go_to(name)
            if getattr(res, 'message', '') == 'running' or not res.success:
                return    # 继续导航
        self._log(f'到达 {name}，进行 OCR 验证')
        self.state = self.ST_OCR_VERIFY

    # ---------- OCR 验证 ----------
    def _tick_ocr(self):
        if self.warehouse is None:
            # 无 OCR → 假定匹配，直接投
            self.state = self.ST_PLACE
            return
        # 臂摆 OCR 观察姿（若 arm 提供）此处不动臂由节点控制
        res = self.warehouse.detect_label(wait_timeout=0.0)
        if getattr(res, 'message', '') == 'running':
            return
        label = res.data.get('label') if res.success else None
        self._log(f'{self._WH_ORDER[self._wh_idx]} OCR → {label}')
        if label is not None and self.target_wh_label and label == self.target_wh_label:
            self.state = self.ST_PLACE
        else:
            self._wh_idx += 1
            self.state = self.ST_TO_WAREHOUSE

    # ---------- 投放 ----------
    def _tick_place(self):
        if self.arm is not None:
            self.arm.set_drop_pose()
            self.arm.set_gripper(open=True)
        self._log(f'已投放到 {self._WH_ORDER[min(self._wh_idx, 2)]}')
        # TTS 确认
        if self.tts:
            self.tts.speak(f'已放到{self.target_wh_label or "仓库"}')
        self.last_result = {'success': True, 'warehouse': self._WH_ORDER[min(self._wh_idx, 2)]}
        self.state = self.ST_DONE

    def reset(self):
        self.state = self.ST_IDLE
        self.last_result = None

    def _log(self, s):
        self._node.get_logger().info(f'[place] {s}')