"""国赛 GraspSkill：物品 base 位 → IK 抓取；够不到（IK 不可解）→ 径向逼近再 IK。

策略（用户确认）：
  step0 输入物品 base_link (x,y,z)（来自 CubeDetectSkill / explore.detected）
  step1 arm.grasp_pitch(x,y,z) 判可达：
        - 可解（pitch 非 None）→ arm.ik_grasp()（含空抓判定）
        - 不可解 → step2
  step2 径向逼近：最多 max_approach 次
        - 每步地盘沿当前朝向前进 radial_step_m（0.05m, 0.1m/s）
        - 停稳后重新 detect 得新 (x,y,z) → 再 grasp_pitch 判可解
        - 可解 → 回到 step1 抓取
        - 到位(lateral≈0)仍不可解 → 倒车一步退回再试
  step3 耗尽仍不可解 → 失败（RETRY 上报，不硬撞）
  step4 空抓（gripped=False）→ 重做（最多 empty_grasp_max 次）

来自 cube_detector/detect，此处重定位供靠近后再判可达；Move-base 逼近由 cmd_vel。
"""
import time


class GraspSkill:
    ST_IDLE = 'IDLE'
    ST_GRASP = 'GRASP'            # 尝试 IK 抓取（含重定位后再判可达）
    ST_APPROACH = 'APPROACH'      # 径向逼近
    ST_DONE = 'DONE'
    ST_FAIL = 'FAIL'

    def __init__(self, node, arm=None, detector=None, cmd_pub=None):
        self._node = node
        self.arm = arm               # ArmSkill
        self.detector = detector     # CubeDetectSkill（重定位用）；None = 只按初始位
        self.cmd_pub = cmd_pub       # Twist publisher
        self._Twist = None

        # 配置（configure 注入）
        self.vx_max = 0.10
        self.radial_step_m = 0.05
        self.max_approach = 3
        self.grasp_offset = (0.25, 0.0, 0.02, 3.14159)
        self.max_grasp_height = 0.10
        self.empty_grasp_max = 2
        self.redetect_period = 0.5

        # 状态
        self.state = self.ST_IDLE
        self.last_result = None      # {'success':bool, 'gripped':bool, 'reason':str}
        self._target = None          # 当前物品 (x,y,z)
        self._approach_left = 0
        self._empty_left = 0
        self.status_cb = None

        try:
            from geometry_msgs.msg import Twist
            self._Twist = Twist
        except Exception:
            self._Twist = None

    def configure(self, *, vx_max=0.10, radial_step_m=0.05, max_approach=3,
                  grasp_offset=None, max_grasp_height=0.10, empty_grasp_max=2,
                  redetect_period=0.5):
        self.vx_max = float(vx_max)
        self.radial_step_m = float(radial_step_m)
        self.max_approach = int(max_approach)
        if grasp_offset:
            self.grasp_offset = tuple(grasp_offset)
        self.max_grasp_height = float(max_grasp_height)
        self.empty_grasp_max = int(empty_grasp_max)
        self.redetect_period = float(redetect_period)

    # ---------- 主流程 ----------
    def grasp(self, x, y, z):
        """启动一次抓取。返回 True=已启动（异步 tick 推进）/ False=不可启动。"""
        if self.state not in (self.ST_IDLE, self.ST_DONE, self.ST_FAIL):
            return False
        self._target = (float(x), float(y), float(z))
        self._approach_left = self.max_approach
        self._empty_left = self.empty_grasp_max
        self.state = self.ST_GRASP
        return True

    def tick(self):
        """由节点周期调用，推进抓取流程。"""
        if self.state == self.ST_GRASP:
            self._tick_attempt()
        elif self.state == self.ST_APPROACH:
            self._tick_approach()

    # ---------- 内部 ----------
    def _tick_attempt(self):
        if self._target is None:
            self.state = self.ST_FAIL
            return
        x, y, z = self._target
        # 高度异常回落
        if z > self.max_grasp_height:
            z = self.grasp_offset[2]
        reach = self._reachable(x, y, z)
        if reach:
            self._do_grasp(x, y, z)
            return
        # 不可达 → 逼近
        self._log(f'IK 不可达 ({x:.3f},{y:.3f},{z:.3f}) → 逼近')
        if self._approach_left <= 0:
            self._fail('IK 无解且逼近次数耗尽')
            return
        self.state = self.ST_APPROACH
        self._approach_left -= 1

    def _reachable(self, x, y, z):
        if self.arm is None:
            return False
        try:
            return self.arm.grasp_pitch(x, y, z) is not None
        except Exception as e:
            self._node.get_logger().warn(f'[grasp] grasp_pitch 异常: {e}')
            return False

    def _advance_once(self):
        """径向逼近一步：cmd_vel 直行 radial_step_m（0.1m/s, 短脉冲+停稳）。"""
        if self._Twist is None or self.cmd_pub is None:
            return
        t = self._Twist()
        t.linear.x = self.vx_max
        dur = self.radial_step_m / self.vx_max if self.vx_max > 0 else 0.0
        end = time.time() + dur
        while time.time() < end:
            self.cmd_pub.publish(t)
            time.sleep(0.05)
        self.cmd_pub.publish(self._Twist())   # 停
        time.sleep(self.redetect_period)       # 停稳

    def _tick_approach(self):
        # 重新 detect 得新位置（dict 取 x,y,z；deril 走沿用）
        new_pos = self._redetect()
        if new_pos is not None:
            self._target = (float(new_pos.get('x', self._target[0])),
                            float(new_pos.get('y', self._target[1])),
                            float(new_pos.get('z', self._target[2])))
        x, y, z = (self._target[0], self._target[1], self._target[2])
        self._approach_left -= 1
        reach = self._reachable(x, y, z)
        if reach:
            self.state = self.ST_GRASP          # 回抓取，不改趋近次数
            return
        # 仍不可解 → 继续靠近或失败
        if self._approach_left <= 0:
            self._fail('IK 仍不可达（逼近耗尽）')
            return
        # lateral 接近 0 仍不可解 → 倒车一步
        if abs(y) < 0.03:
            self._retreat_once()
        self.state = self.ST_APPROACH
        self._advance_once()

    def _redetect(self):
        """用 detector 重定位物品（若无 detector 则返回 None=沿用当前位）。"""
        if self.detector is None:
            return None
        try:
            return self.detector.detect()
        except Exception as e:
            self._node.get_logger().warn(f'[grasp] 重定位失败: {e}')
            return None

    def _retreat_once(self):
        if self._Twist is None or self.cmd_pub is None:
            return
        t = self._Twist()
        t.linear.x = -self.vx_max
        end = time.time() + self.radial_step_m / (self.vx_max or 0.1)
        while time.time() < end:
            self.cmd_pub.publish(t)
            time.sleep(0.05)
        self.cmd_pub.publish(self._Twist())
        time.sleep(self.redetect_period)

    def _do_grasp(self, x, y, z):
        if self.arm is None:
            self._fail('无臂')
            return
        res = self.arm.ik_grasp(x, y, z)
        if not res.success:
            # running → 下 tick 继续；fail → 重试或失败
            if getattr(res, 'message', '') == 'running':
                self._log('ik_grasp running，继续')
                return
            self._fail(f'ik_grasp 失败: {res.message}')
            return
        gripped = (res.data or {}).get('gripped', True)
        if not gripped and self._empty_left > 0:
            self._empty_left -= 1
            self._log(f'空抓（gripped=False），重做识别抓取 {self._empty_left + 1}/')
            # 回操作：重新识别物品（detector）→ 再抓
            newpos = self._redetect()
            if newpos is not None:
                self._target = newpos
            self.state = self.ST_GRASP
            return
        self.last_result = {'success': True, 'gripped': gripped, 'reason': 'done'}
        self.state = self.ST_DONE
        self._log(f'抓取完成 gripped={gripped}')

    def _fail(self, reason):
        self.last_result = {'success': False, 'gripped': False, 'reason': reason}
        self.state = self.ST_FAIL
        self._log(f'抓取失败: {reason}')

    def reset(self):
        self.state = self.ST_IDLE
        self.last_result = None

    @property
    def target(self):
        return self._target

    def _log(self, s):
        self._node.get_logger().info(f'[grasp] {s}')