"""机械臂能力封装：关节 PWM 姿态（arm_poses.yaml 配置）+ 路线 B 自解 IK 抓取 + 夹爪。

姿态（关节 PWM 直控，见 config/arm_poses.yaml）：
- set_pose(name)：navigation / located_item / located_white_box / drop，
  发 /servo_controller(ServosPosition, pulse)。姿态值现场逐姿调试，见配置文件备注。
- 抓取走路线 B：`_kin.solve_ik` 自解 IK → `angle_to_pwm` → 发 `/servo_controller` PWM 直控
  （不经 arm_controller 的 set_pick_target/pick/place）。

夹爪独立控制：set_gripper(open/close)。张开 PWM=1000、闭合=1500（记录）。"""
import math
import time

from std_srvs.srv import Trigger, SetBool
from rclpy.callback_groups import ReentrantCallbackGroup

from .base_skill import SkillResult, check_mission_stop, wait_future
from ..utils.yaml_loader import load_config

# 关节名 -> 舵机 id（与 config/arm_poses.yaml 对应）
_JOINT_MAP = {
    'arm_joint1': 0, 'arm_joint2': 1, 'arm_joint3': 2,
    'arm_joint4': 3, 'arm_joint5': 4, 'r_joint': 5,
}

# 夹爪开/闭 PWM（pulse，bus servo id5/r_joint；arm_poses.yaml 记录 open=1000 close=1500）
_GRIP_OPEN_PWM = 1000.0
_GRIP_CLOSE_PWM = 1500.0  # Upper limit for r_joint in servo_controller.yaml.
# 夹爪到位判定容差：实际读回与目标差 < 此 ticks 视为到位（开爪/开闭确认）
_GRIP_PULSE_TOL = 120
# 空抓判定容差：夹爪的实际位置足够接近完全闭合目标时，视为疑似空抓。
# 用户明确要求 50 容差（阈值 1450），避免 120 把"夹到物品"误判成"空抓"。
_GRIP_EMPTY_TOL = 50


def _gripper_has_contact(pwm):
    return _GRIP_OPEN_PWM + _GRIP_PULSE_TOL < pwm < _GRIP_CLOSE_PWM - _GRIP_EMPTY_TOL


class ArmSkill:
    def __init__(self, node, dry_run=False, arm_poses_file='arm_poses.yaml'):
        self._node = node
        self._dry_run = dry_run
        self._poses = load_config(arm_poses_file) if not dry_run else {}
        self._home_client = node.create_client(Trigger, '/arm_controller/go_home')
        self._work_client = node.create_client(Trigger, '/arm_controller/go_work')
        self._gripper_client = node.create_client(SetBool, '/arm_controller/set_gripper')
        try:
            from car1_servo_controller_msgs.msg import ServosPosition, ServoPosition
            self._ServosPosition = ServosPosition
            self._ServoPosition = ServoPosition
        except Exception as e:
            self._node.get_logger().warn(f'ServosPosition 消息不可用: {e}')
            self._ServosPosition = self._ServoPosition = None
        self._servo_pub = None

        # 方案 C 到位判定：订阅下位机被动上报的实际位姿（pulse，已减 offset）
        self._id_to_joint = {v: k for k, v in _JOINT_MAP.items()}
        self._servo_states_msg = None
        self._servo_received_at = 0.0
        self._servo_callback_group = ReentrantCallbackGroup()
        try:
            from car1_base_driver_msgs.msg import BusServoStates
            node.create_subscription(BusServoStates, '/car1_base_driver/bus_servo/states',
                                     self._on_servo_states, 1,
                                     callback_group=self._servo_callback_group)
        except Exception as e:
            self._node.get_logger().warn(f'BusServoStates 订阅失败（到位判定禁用）: {e}')
        # 被动上报帧序号：判定新帧/陈旧帧用，避免拿陈旧缓存误判"已停/未停"
        self._servo_seq = 0
        # 最近一次姿态到位失败的具体原因，供上层任务分类处理。
        self.last_pose_fault = None
        self.grasp_closure_sent = False

    def _on_servo_states(self, msg):
        self._servo_states_msg = msg
        self._servo_seq += 1
        self._servo_received_at = time.monotonic()

    # ---------- 关节 PWM 姿态（config/arm_poses.yaml） ----------

    def set_pose(self, pose_name: str, *, pan_deg=0.0, tilt_deg=0.0):
        """按 arm_poses.yaml 里的姿态名，发 ServosPosition 到 /servo_controller。

        只发该姿态定义的**臂关节**(arm_joint1~5) PWM；夹爪(r_joint/id5)一律不在此下发，
        夹爪独立控制（ik_grasp 的 _servo_pwm / set_gripper 服务）。这样抬臂/摆姿态时
        不会顺带驱动夹爪，避免"夹爪收起和抬起机械臂一起执行"。
        dry_run 或姿态缺失时打告警并放行（不阻塞任务）。
        """
        if self._dry_run:
            self._node.get_logger().info(f'[arm][dry-run] set_pose({pose_name}) 跳过')
            return SkillResult.ok(data={'pose': pose_name})
        pose = self._poses.get(pose_name)
        if pose is None:
            self._node.get_logger().warn(f'[arm] ★arm_poses.yaml 无姿态 {pose_name}，跳过')
            return SkillResult.fail(f'arm pose configuration unavailable: {pose_name}')
        positions = self._pose_target_pulses(pose_name, pan_deg=pan_deg, tilt_deg=tilt_deg)
        duration = pose.get('duration', 1.5)

        if self._ServosPosition is None:
            self._node.get_logger().warn(f'[arm] ServosPosition 不可用，无法发 {pose_name}')
            return SkillResult.fail('servo position message unavailable')

        msg = self._ServosPosition()
        msg.duration = float(duration)
        msg.position_unit = 'pulse'
        for joint, sid in _JOINT_MAP.items():
            if joint in positions:
                sv = self._ServoPosition()
                sv.id = sid
                sv.position = float(positions[joint])
                msg.position.append(sv)

        if self._servo_pub is None:
            self._servo_pub = self._node.create_publisher(
                self._ServosPosition, '/servo_controller', 10)
        for _ in range(5):
            check_mission_stop(self._node)
            self._servo_pub.publish(msg)
            self._pump_servo_feedback(0.1)
        self._node.get_logger().info(f'[arm] set_pose {pose_name} (dur={duration}s)')
        return SkillResult.ok(data={'pose': pose_name})

    # ---------- 业务姿态封装（映射到 arm_poses.yaml） ----------

    def pose_duration(self, pose_name: str) -> float:
        """返回 arm_poses.yaml 里某姿态的运动时长(秒)，缺失/无 duration 回退 1.5s。

        用于下发姿态后等待机械臂实际运动到位（set_pose 只发指令不等待）。
        """
        if self._dry_run:
            return 0.0
        pose = self._poses.get(pose_name)
        if pose is None:
            return 1.5
        return float(pose.get('duration', 1.5))

    _POSE_PULSE_TOL = 30        # 到位容差：实际读回 PWM 与目标 PWM 之差(ticks)
    _POSE_RETRY_MAX = 3        # 超容差重试次数（每次间隔 0.5s）
    _POSE_READ_TIMEOUT = 3.0   # refresh_positions 服务超时(秒)
    # 到位判定前"等运动真正结束"：读回连续两帧变化 ≤ _POSE_SETTLE_TICKS 视为已停再比对，
    # 避免读在运动途中把途中值当"未到位"误判（物理其实最后到位了）。
    _POSE_SETTLE_POLL = 0.3    # 稳定轮询间隔(秒)
    _POSE_SETTLE_TICKS = 8     # 相邻两帧变化阈值(ticks)，小于等于视为已停
    _POSE_SETTLE_TIMEOUT = 6.0 # 等待连续稳定反馈的最长时间(秒)

    def _pose_target_pulses(self, pose_name: str, *, pan_deg=0.0, tilt_deg=0.0) -> dict:
        """返回 arm_poses.yaml 某姿态的 {关节名: 目标PWM}，缺失返回空 dict。"""
        pose = self._poses.get(pose_name) if not self._dry_run else None
        if pose is None:
            return {}
        targets = {j: float(p) for j, p in pose.get('positions', {}).items()
                   if j != 'r_joint'}
        if pan_deg and 'arm_joint1' in targets:
            offset_pw = round(math.radians(pan_deg) / self._RAD_PER_PWM)
            targets['arm_joint1'] += offset_pw
        if tilt_deg and 'arm_joint4' in targets:
            offset_pw = round(math.radians(tilt_deg) / self._RAD_PER_PWM)
            targets['arm_joint4'] += offset_pw
        return targets

    def wait_pose_done(self, pose_name: str, require_feedback=False, *,
                       pan_deg=0.0, tilt_deg=0.0, feedback_first=False):
        """等待预设姿态到位。

        需要反馈时，在限定时间内等待连续两帧新上报同时稳定且落在目标容差内。
        feedback_first 用于投放时立即开始检查新反馈。
        观察位复位等非严格调用在缺少到位反馈时告警并继续。
        """
        self.last_pose_fault = None
        if self._dry_run:
            return True
        d = self.pose_duration(pose_name)
        targets = self._pose_target_pulses(pose_name, pan_deg=pan_deg, tilt_deg=tilt_deg)   # 到位判定仅 arm 关节（夹爪独立）
        if not targets:
            self.last_pose_fault = {
                'pose': pose_name, 'reason': 'no_target_pulses'}
            self._node.get_logger().warn(
                f'[arm] ★{pose_name} 无目标 PWM，无法判到位，跳过')
            return not require_feedback
        if d > 0 and not (require_feedback and feedback_first):
            self._node.get_logger().info(f'[arm] 等待 {pose_name} 运动完成 ({d:.1f}s)')
            self._pump_servo_feedback(d)

        read = self._wait_pulses_settled(list(targets),
                                        targets=targets if require_feedback else None)
        if read is None:
            self.last_pose_fault = {
                'pose': pose_name, 'reason': 'no_feedback'}
            self._node.get_logger().warn(
                f'[arm] {pose_name} 未在时限内确认到位')
            return not require_feedback
        missing = [j for j in targets if j not in read]
        if missing:
            self.last_pose_fault = {
                'pose': pose_name, 'reason': 'missing_joints',
                'missing': missing}
            self._node.get_logger().warn(
                f'[arm] ★{pose_name} 读回缺关节 {missing}，跳过到位判定')
            return not require_feedback
        devs = {j: abs(read[j] - targets[j]) for j in targets}
        max_dev = max(devs.values())
        if max_dev <= self._POSE_PULSE_TOL:
            self.last_pose_fault = None
            self._node.get_logger().info(
                f'[arm] {pose_name} 到位（最大偏差 {max_dev:.0f} ticks ≤ {self._POSE_PULSE_TOL}）')
            return True
        self.last_pose_fault = {
            'pose': pose_name, 'reason': 'deviation',
            'max_dev': float(max_dev),
            'joints': {j: float(v) for j, v in devs.items()},
            'targets': {j: float(v) for j, v in targets.items()},
            'read': {j: float(v) for j, v in read.items()},
        }
        self._log_pulse_diff(pose_name, self._all_pose_targets(pose_name), read, max_dev)
        return not require_feedback

    def _all_pose_targets(self, pose_name: str) -> dict:
        """返回 arm_poses.yaml 某姿态全部关节目标（含 r_joint，仅用于日志展示）。"""
        if self._dry_run:
            return {}
        pose = self._poses.get(pose_name) or {}
        return pose.get('positions', {})

    def _log_pulse_diff(self, pose_name, full_targets, read, max_dev):
        """未到位时打印 ID0-5 全舵机「目标/当前/偏差」，便于定位卡住的关节。"""
        cells = []
        for joint, sid in sorted(_JOINT_MAP.items(), key=lambda kv: kv[1]):
            t = full_targets.get(joint)
            c = read.get(joint)
            t_s = f'{t:.0f}' if t is not None else '--'
            c_s = f'{c:.0f}' if c is not None else '--'
            d_s = f'{abs(c - t):.0f}' if (t is not None and c is not None) else '--'
            name = joint[4:] if joint.startswith('arm_') else joint
            cells.append(f'id{sid} {name}: 目标{t_s} 当前{c_s} 差{d_s}')
        self._node.get_logger().warn(
            f'[arm] ★{pose_name} 未到位（最大偏差 {max_dev:.0f} > '
            f'{self._POSE_PULSE_TOL}）\n    ' + ' | '.join(cells))

    def _read_new_sample(self, after_seq: int):
        """只在被动上报推进到 after_seq 之后返回 (seq, {joint:pulse})，否则 (after_seq, None)。"""
        seq = self._servo_seq
        if seq <= after_seq:
            return after_seq, None
        return seq, self._read_actual_pulses()

    def _wait_pulses_settled(self, joints, targets=None, *, target_tolerance=None):
        """Wait for two stable reports, optionally requiring joint target tolerance."""
        tolerance = self._POSE_PULSE_TOL if target_tolerance is None else target_tolerance
        prev_seq = self._servo_seq
        prev = None
        last_deviation = None
        deadline = time.monotonic() + self._POSE_SETTLE_TIMEOUT
        while time.monotonic() < deadline:
            seq, current = self._read_new_sample(prev_seq)
            if seq > prev_seq:
                prev_seq = seq
                if current is None or any(joint not in current for joint in joints):
                    prev = None
                else:
                    last_deviation = (
                        max(abs(current[joint] - targets[joint]) for joint in joints)
                        if targets is not None else None
                    )
                    if last_deviation is not None and last_deviation > tolerance:
                        prev = None
                    else:
                        if prev is not None and all(
                            abs(current[joint] - prev[joint]) <= self._POSE_SETTLE_TICKS
                            for joint in joints
                        ):
                            return current
                        prev = current
            self._pump_servo_feedback(self._POSE_SETTLE_POLL)

        if last_deviation is not None:
            self._node.get_logger().warn(
                f'[arm] 等待到位超时，最后一帧最大偏差 {last_deviation:.0f} ticks')
        return None

    def _read_actual_pulses(self):
        """读下位机被动上报的实际位姿缓存，返回 {关节名: 逻辑PWM}。

        订阅 /car1_base_driver/bus_servo/states 最新一帧（position 已减 offset），
        按 舵机id->关节名 映射回 {关节名: 实际PWM}。不再 active 下发读舵机，
        避免串口主动读引发下位机卡死。上报未到/无数据返回 None，由上层重试。
        """
        msg = self._servo_states_msg
        if msg is None or not getattr(msg, 'position', None):
            return None
        out = {}
        for i, ps in enumerate(msg.position):
            if i >= len(msg.valid) or not msg.valid[i]:
                continue
            sid = msg.id[i] if i < len(msg.id) else i
            joint = self._id_to_joint.get(sid)
            if joint is not None:
                out[joint] = float(ps)
        return out if out else None

    def _read_gripper_pwm(self):
        """读夹爪(id5/r_joint)实际 PWM；无数据返回 None。"""
        read = self._read_actual_pulses()
        return read.get('r_joint') if read else None

    def _gripper_is_open(self):
        """夹爪是否在张开位（实际 PWM 接近 open=1000）。读回不可用返回 None。"""
        p = self._read_gripper_pwm()
        if p is None:
            return None
        return abs(p - _GRIP_OPEN_PWM) <= _GRIP_PULSE_TOL

    def _gripper_is_closed(self):
        """夹爪是否完全闭合（实际 PWM 接近 close=1500，窄容差）。读回不可用返回 None。

        仅用于空抓判定：读回 ≥ close-50(=1450) 说明夹爪闭到底 = 没夹到东西；
        夹到物品时停在 (close-120, close-50) 之间，不算闭合。
        """
        p = self._read_gripper_pwm()
        if p is None:
            return None
        return abs(p - _GRIP_CLOSE_PWM) <= _GRIP_EMPTY_TOL

    def set_observe(self, pose='located_item'):
        """进入 pickup 识别+抓取前姿态 -> located_item（state GOTO_PICKUP / LOCATE / CLASSIFY）。"""
        return self.set_pose(pose)

    def set_overhead(self, pose='located_item'):
        """看方块顶面精识别姿态 → located_item（偏斜向下，CLASSIFY 前）。"""
        return self.set_pose(pose)

    def set_navigation(self):
        """导航行驶收起姿态 → navigation。"""
        return self.set_pose('navigation')

    def set_located_white_box(self):
        """到仓库看白线框姿态 → located_white_box（投放前 frame_align 定位）。"""
        return self.set_pose('located_white_box')

    # 搜索视角（LOCATE）：在 located_item 观察位基础上，摆动某个关节 deg°（横向=arm_joint1/J1，
    # 纵向=arm_joint4/J4）。中心 PWM 取自 arm_poses.yaml 的 located_item，避免硬编码漂移。
    # PWM↔弧度 0.002356 rad/PWM（270° 舵机，见 kinematics/transform.py）。
    _RAD_PER_PWM = 0.002356
    _OBSERVE_POSE = 'located_item'
    _PAN_DUR_S = 0.8

    def observe_pan(self, joint, deg, duration=None):
        """把观察位关节(joint)摆到 located_item 该关节 ±deg°（绝对位置，扫视角找画面外目标）。

        joint ∈ 'arm_joint1'(横向) / 'arm_joint4'(纵向)。中心 = located_item 该关节 PWM。
        """
        if self._dry_run or self._ServosPosition is None:
            self._node.get_logger().info(f'[arm] observe_pan {joint} {deg:+.0f}° (dry/不可用，跳过)')
            return
        pose = (self._poses or {}).get(self._OBSERVE_POSE, {})
        center = float((pose.get('positions', {}) or {}).get(joint, 1500.0))
        sid = _JOINT_MAP.get(joint)
        if sid is None:
            self._node.get_logger().warn(f'[arm] observe_pan 未知关节 {joint}，跳过')
            return
        rad = math.radians(float(deg))
        pwm = int(round(center + rad / self._RAD_PER_PWM))
        pwm = max(500, min(2500, pwm))
        dur = duration if duration is not None else self._PAN_DUR_S
        msg = self._ServosPosition()
        msg.duration = float(dur)
        msg.position_unit = 'pulse'
        sv = self._ServoPosition()
        sv.id = sid
        sv.position = float(pwm)
        msg.position.append(sv)
        if self._servo_pub is None:
            self._servo_pub = self._node.create_publisher(
                self._ServosPosition, '/servo_controller', 10)
        for _ in range(5):
            check_mission_stop(self._node)
            self._servo_pub.publish(msg)
            self._pump_servo_feedback(0.1)
        self._node.get_logger().info(f'[arm] observe_pan {joint} {deg:+.0f}° → id{sid} pwm={pwm} (dur={dur}s)')
        self._pump_servo_feedback(dur + 0.3)  # 等相机稳定，再 detect

    def pan_j1_deg(self, deg, duration=None):
        """兼容旧接口：arm_joint1 横向摆位。"""
        self.observe_pan('arm_joint1', deg, duration)

    def pan_j4_deg(self, deg, duration=None):
        """arm_joint4 纵向倾摆位（纵向搜索）。"""
        self.observe_pan('arm_joint4', deg, duration)

    def reset_observe(self):
        """摆回观察位 located_item（横向/纵向 0 偏置）。"""
        self.set_observe()
        self.wait_pose_done(self._OBSERVE_POSE)

    def set_drop_pose(self):
        """投放姿态 → drop（把方块放进线框）。"""
        return self.set_pose('drop')

    # ---------- 路线 B：brics 侧 IK 解算 + PWM 分步抓取（不用 arm_controller auto-pitch） ----------

    # pitch 扫描：IK 在 (x,y,z) 固定的情况下，夹爪偏置段(tool)方向随 pitch 前倾能"够得更远"。
    # 默认从 180°(垂直向下，最稳) 往下扫到 145°(最下倾)：近物 180° 可解就直接垂直抓，
    # 远物 180° 不可解才递减到 145°~180° 之间找第一个可解下倾角 —— 保证"能垂直就垂直"。
    _GRASP_PITCH_START = math.pi                # 扫描起始：垂直向下（近物最稳，默认优先）
    _GRASP_PITCH_END = math.radians(145)        # 扫描结束：最下倾（远距兜底）
    _GRASP_PITCH_STEP = math.radians(2)         # 扫描步长
    # 肘关节(arm_joint3/q3)最小有效弯曲角(rad)：IK 数学上"可解"但肘角≈0 表示臂全伸/奇异位形，
    # 实际够不到也抓不稳（对应"180 能解但抓不到、145 才抓到"）。低于此角视为不可抓，跳过该 pitch。
    _ELBOW_MIN_RAD = math.radians(20)
    _GRASP_APPROACH_M = .035
    _GRASP_BASE_TOL_TICKS = 2
    _GRASP_BASE_MAX_TRIM_TICKS = 4

    def _elbow_ok(self, q) -> bool:
        """肘关节 q3 弯曲角足够才认为该 pitch 真可抓；q3≈0 = 臂全伸/奇异。"""
        if not q or len(q) < 3:
            return False
        return abs(float(q[2])) >= self._ELBOW_MIN_RAD

    def grasp_pitch(self, x, y, z, pitch_start=None, pitch_end=None, *, require_approach=False):
        """从 pitch_start(默认 180°) 向 pitch_end(默认 145°) 递减扫描，返回第一个可解 pitch。

        垂直向下(180°)最稳、抓取成功率最高；只有 180° 不可解（远距）才下倾够。
        故从 180 起扫，近物直接落垂直解；远物递减到 145 取第一个可下倾解。
        「可解」= IK 无 error 且肘角 ≥ _ELBOW_MIN_RAD（臂有真实弯曲），避免把臂全伸/奇异
        位形当可抓。供 ik_grasp 实际抓取 + LOCATE 判"够不够得着"复用。全不可解返回 None。
        """
        p0 = pitch_start if pitch_start is not None else self._GRASP_PITCH_START
        pend = pitch_end if pitch_end is not None else self._GRASP_PITCH_END
        if p0 < pend:
            p0, pend = pend, p0
        step = self._GRASP_PITCH_STEP
        n = int((p0 - pend) / step) + 1
        for i in range(n):
            cand = p0 - i * step
            try:
                from . import _kin
                q = _kin.solve_ik(x, y, z, cand)
            except Exception:
                q = None
            if not self._elbow_ok(q):
                continue
            if require_approach and not self._elbow_ok(
                _kin.solve_ik(x, y, z + self._GRASP_APPROACH_M, cand)
            ):
                continue
            return cand
        return None

    def ik_grasp(self, x, y, z, pitch=None, wait_move=1.5, *,
                 wrist_yaw=None, alternate_edge=False) -> SkillResult:
        """brics 自解 IK → 开爪并对准底座/腕部 → 悬停校准 → 下抓并闭合。

        步骤：grasp_pitch 在 180°→145° 内找可解 pitch（近物 180° 垂直、远物自动下倾）
        → angle2pulse → /servo_controller。同步完成，失败返回 fail。
        """
        self.grasp_closure_sent = False
        if self._dry_run:
            return SkillResult.ok(data={'op': 'ik_grasp', 'x': x, 'y': y, 'z': z})

        # 1) pitch 扫描找可解角 → IK 解算 q1..q5
        if pitch is None:
            pitch = self.grasp_pitch(x, y, z, require_approach=wrist_yaw is not None)
            if pitch is None:
                self._node.get_logger().warn(
                    f'[arm] ik_grasp 无可行解（({x:.3f},{y:.3f},{z:.3f}) '
                    f'pitch 180°~145° 均超可达/超限位）')
                return SkillResult.fail('ik no solution in pitch range')
        try:
            from . import _kin
            q = _kin.solve_ik(x, y, z, pitch)
        except Exception as e:
            self._node.get_logger().warn(f'[arm] ik_grasp IK 解算失败: {e}')
            return SkillResult.fail(f'ik failed: {e}')

        if q is None:
            self._node.get_logger().warn(
                f'[arm] ik_grasp 无可行解（({x:.3f},{y:.3f},{z:.3f}) pitch={pitch:.3f}）')
            return SkillResult.fail('ik no solution')

        base_id = _JOINT_MAP['arm_joint1']
        wrist_id = _JOINT_MAP['arm_joint5']
        align_ids = (base_id, wrist_id) if wrist_yaw is not None else (base_id,)
        approach_pwm = None
        if wrist_yaw is not None:
            if not math.isfinite(wrist_yaw):
                return SkillResult.fail('invalid cube edge angle')
            wrist = _kin.grasp_wrist_angle(q, wrist_yaw, alternate_edge)
            if wrist is None:
                return SkillResult.fail('cube edge cannot be aligned at current pitch')
            q[4] = wrist
            above = _kin.solve_ik(x, y, z + self._GRASP_APPROACH_M, pitch)
            if not self._elbow_ok(above):
                return SkillResult.fail('ik no safe approach above cube')
            approach_pwm = [pair for pair in _kin.angle_to_pwm(above)
                            if pair[0] not in align_ids]
            self._node.get_logger().info(
                f'[arm] 顶面边角={math.degrees(wrist_yaw):.1f}° 腕关节={math.degrees(wrist):.1f}°')

        # 2) 角度 → PWM
        pwm_pairs = _kin.angle_to_pwm(q)
        self._node.get_logger().info(
            f'[arm] ik_grasp IK 解: {pwm_pairs}（x={x:.3f} y={y:.3f} z={z:.3f} pitch={pitch:.3f}）')

        # 3) 观察位同批张爪、转底座和转腕，确认对准后再移动臂体。
        base_pwm = [pair for pair in pwm_pairs if pair[0] == base_id]
        wrist_pwm = [pair for pair in pwm_pairs
                     if pair[0] == wrist_id and wrist_id in align_ids]
        opening_pwm = [(_JOINT_MAP['r_joint'], _GRIP_OPEN_PWM)] + base_pwm + wrist_pwm
        motion = '张开夹爪+转底座+转腕' if wrist_pwm else '张开夹爪+转底座'
        self._node.get_logger().info(f'[arm] ik_grasp {motion} 同批下发 {opening_pwm}')
        self._servo_pwm(opening_pwm, duration=1.2)
        if not self._wait_joint_pwm(base_pwm, '底座', 1.5):
            return SkillResult.fail('arm base position unconfirmed')
        if wrist_pwm and not self._wait_joint_pwm(wrist_pwm, '腕部', 0.0):
            return SkillResult.fail('arm approach position unconfirmed')
        # 抓前校验夹爪确实张开（读回 id5≈1000）；未张开则重发张开一次
        if not self._wait_gripper_open():
            self._node.get_logger().warn('[arm] ik_grasp 夹爪未确认张开，重发张开')
            self._servo_pwm([(5, _GRIP_OPEN_PWM)], duration=1.0)
            if not self._wait_gripper_open():
                return SkillResult.fail('gripper opening unconfirmed')

        # 靠近方块和下抓沿用已对准的腕部位置，并把腕部保留在到位检查中。
        if approach_pwm:
            self._servo_pwm(approach_pwm, duration=1.5)
            if not self._wait_joint_pwm(
                    approach_pwm + wrist_pwm, '方块上方', 1.5, report_feedback=True):
                return SkillResult.fail('arm approach position unconfirmed')
            base_goal = base_pwm[0][1]
            readback = self._read_actual_pulses() or {}
            base_actual = readback.get('arm_joint1')
            if (base_actual is None or not math.isfinite(base_actual)
                    or time.monotonic() - self._servo_received_at > 0.3):
                self._node.get_logger().warn(
                    f'[arm] 悬停底座 arm_joint1 目标 {base_goal:.0f} ticks，缺少新鲜回读')
            else:
                base_error = base_actual - base_goal
                self._node.get_logger().info(
                    f'[arm] 悬停底座 arm_joint1 目标 {base_goal:.0f}，'
                    f'回读 {base_actual:.0f}，差值 {base_error:+.0f} ticks')
                if abs(base_error) > self._GRASP_BASE_TOL_TICKS:
                    max_trim = self._GRASP_BASE_MAX_TRIM_TICKS
                    trim = max(-max_trim, min(max_trim, round(-base_error)))
                    adjusted_goal = max(500, min(2500, base_goal + trim))
                    self._node.get_logger().info(
                        f'[arm] 悬停底座微调，原目标 {base_goal:.0f}，下发 {adjusted_goal:.0f} ticks')
                    self._servo_pwm([(base_id, adjusted_goal)], duration=0.4)
                    self._pump_servo_feedback(0.45)
                    aligned = self._wait_pulses_settled(
                        ['arm_joint1'], targets={'arm_joint1': base_goal},
                        target_tolerance=self._GRASP_BASE_TOL_TICKS)
                    if aligned is None:
                        self._node.get_logger().warn('[arm] 悬停底座微调后未确认到位')
                        return SkillResult.fail('arm approach position unconfirmed')
                    self._node.get_logger().info(
                        f"[arm] 悬停底座微调到位，回读 {aligned['arm_joint1']:.0f} ticks")

        # 4) 移动其余关节到 IK 抓取位。
        arm_pwm = [pair for pair in pwm_pairs if pair[0] not in align_ids]
        if arm_pwm:
            self._node.get_logger().info(f'[arm] ik_grasp 臂体到 IK 位: {arm_pwm}')
            self._servo_pwm(arm_pwm, duration=1.5)
            if not self._wait_joint_pwm(
                    arm_pwm + wrist_pwm, '臂体', 1.5, report_feedback=True):
                return SkillResult.fail('arm grasp position unconfirmed')

        # 5) 闭合夹爪；在等待期间继续处理独立组中的被动舵机反馈。
        retry_deadline = time.monotonic() + 4.0
        self.grasp_closure_sent = True
        self._servo_pwm([(5, _GRIP_CLOSE_PWM)], duration=1.0)
        self._pump_servo_feedback(1.5)
        feedback = self._wait_gripper_closed(retry_deadline)
        if feedback is None:
            return SkillResult.fail('gripper closure unconfirmed (stale, invalid or moving feedback)')
        pwm = feedback['r_joint']
        if _gripper_has_contact(pwm):
            # Let the padded jaws settle against the cube before lifting.
            settle_deadline = time.monotonic() + 3.0
            self._servo_pwm([(5, _GRIP_CLOSE_PWM)], duration=0.6)
            self._pump_servo_feedback(0.8)
            seated = self._wait_gripper_closed(settle_deadline)
            if seated is None:
                return SkillResult.fail('gripper seating feedback unavailable')
            self._node.get_logger().info(
                f"[arm] 同一闭合目标复压，夹爪反馈 {pwm:.0f} → {seated['r_joint']:.0f} ticks")
            pwm = seated['r_joint']
        self._node.get_logger().info(f'[arm] 闭爪稳定反馈 {pwm:.0f} ticks')
        return SkillResult.ok(data={'op': 'ik_grasp', 'gripped': _gripper_has_contact(pwm),
                                    'gripper_pwm': pwm})

    def _wait_gripper_closed(self, deadline):
        """Wait for new agreeing readings, giving a slow closure time to finish."""
        seq = self._servo_seq
        previous = None
        open_pair = None
        while time.monotonic() < deadline:
            new_seq, current = self._read_new_sample(seq)
            if new_seq > seq:
                seq = new_seq
                pwm = current.get('r_joint') if current else None
                if pwm is None or not math.isfinite(pwm) or not 500 <= pwm <= 2500:
                    previous = open_pair = None
                else:
                    if previous is not None and abs(previous - pwm) <= self._POSE_SETTLE_TICKS:
                        if (_gripper_has_contact(pwm) and _gripper_has_contact(previous)
                                or all(abs(p - _GRIP_CLOSE_PWM) <= _GRIP_EMPTY_TOL
                                       for p in (previous, pwm))):
                            return current
                        if all(abs(p - _GRIP_OPEN_PWM) <= self._POSE_SETTLE_TICKS
                               for p in (previous, pwm)):
                            open_pair = current
                        else:
                            open_pair = None
                    else:
                        open_pair = None
                    previous = pwm
            self._pump_servo_feedback(self._POSE_SETTLE_POLL)
        return open_pair if time.monotonic() - self._servo_received_at <= 0.3 else None

    def _pump_servo_feedback(self, duration):
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            check_mission_stop(self._node)
            wait = min(0.05, deadline - time.monotonic())
            if wait <= 0:
                break
            executor = getattr(self._node, 'executor', None)
            if executor is None:
                time.sleep(wait)
            else:
                executor.spin_once(timeout_sec=wait)
        check_mission_stop(self._node)

    def _wait_gripper_open(self, tries=4):
        """等夹爪张开到位（读回≈1000），最多 tries 次，每次 0.4s。成功返回 True。"""
        for _ in range(tries):
            if self._fresh_gripper_is_open():
                return True
            self._pump_servo_feedback(0.4)
        return self._fresh_gripper_is_open()

    def _fresh_gripper_is_open(self):
        return (time.monotonic() - self._servo_received_at <= 0.3
                and self._gripper_is_open() is True)

    def wait_release_done(self):
        """Confirm gripper opening through fresh servo feedback after placement."""
        after_seq = self._servo_seq
        deadline = time.monotonic() + 2.8
        while time.monotonic() < deadline:
            if self._servo_seq > after_seq and self._fresh_gripper_is_open():
                return True
            self._pump_servo_feedback(.1)
        return False

    def wait_grasp_retained(self):
        """Check stable gripper feedback received after completing the lift."""
        feedback = self._wait_gripper_closed(time.monotonic() + 3.0)
        if feedback is None:
            return None
        pwm = feedback['r_joint']
        self._node.get_logger().info(f"[arm] 抬臂后夹爪反馈 {pwm:.0f} ticks")
        return _gripper_has_contact(pwm)

    def _wait_joint_pwm(self, pwm_pairs, label: str, duration: float, *, report_feedback=False):
        """Wait for all commanded joints to settle within the preset tolerance."""
        targets = {joint: pulse for joint, sid in _JOINT_MAP.items()
                   for servo_id, pulse in pwm_pairs if sid == servo_id}
        if not targets:
            return False
        self._pump_servo_feedback(duration)
        read = self._wait_pulses_settled(list(targets), targets=targets)
        if report_feedback:
            feedback = read
            if feedback is None and time.monotonic() - self._servo_received_at <= 0.3:
                feedback = self._read_actual_pulses()
            actuals = feedback or {}
            status = '到位' if read is not None else '超时'
            fields = []
            for joint, target in targets.items():
                actual = actuals.get(joint)
                if actual is None or not math.isfinite(actual):
                    fields.append(f'{joint} 目标 {target:.0f} 缺少新鲜回读')
                else:
                    fields.append(f'{joint} 目标 {target:.0f} 回读 {actual:.0f} '
                                  f'差 {actual - target:+.0f}')
            self._node.get_logger().info(
                f'[arm] {label} 关节回读（{status}）ticks | ' + ' | '.join(fields))
        if read is None:
            self._node.get_logger().warn(f'[arm] {label}未在时限内确认到位')
            return False
        return True

    def _servo_pwm(self, pwm_pairs, duration=2.0):
        """发关节 PWM 到 /servo_controller（angle2pulse 输出 [[id,pwm],...]）。"""
        if self._ServosPosition is None:
            self._node.get_logger().warn('[arm] ServosPosition 不可用，_servo_pwm 跳过')
            return
        msg = self._ServosPosition()
        msg.duration = float(duration)
        msg.position_unit = 'pulse'
        for sid, pwm in pwm_pairs:
            sv = self._ServoPosition()
            sv.id = int(sid)
            sv.position = float(pwm)
            msg.position.append(sv)
        if self._servo_pub is None:
            self._servo_pub = self._node.create_publisher(
                self._ServosPosition, '/servo_controller', 10)
        for _ in range(5):
            check_mission_stop(self._node)
            self._servo_pub.publish(msg)
            self._pump_servo_feedback(0.1)

    # ---------- 简单服务（阻塞同步，快） ----------

    def go_home(self, timeout=8.0) -> SkillResult:
        if self._dry_run:
            return SkillResult.ok()
        if not self._home_client.service_is_ready():
            return SkillResult.fail('go_home service not ready')
        return wait_future(self._node,
                           self._home_client.call_async(Trigger.Request()),
                           timeout=timeout)

    def go_work(self, timeout=8.0) -> SkillResult:
        if self._dry_run:
            return SkillResult.ok()
        if not self._work_client.service_is_ready():
            return SkillResult.fail('go_work service not ready')
        return wait_future(self._node,
                           self._work_client.call_async(Trigger.Request()),
                           timeout=timeout)

    def set_gripper(self, open: bool, timeout=5.0) -> SkillResult:
        if self._dry_run:
            return SkillResult.ok()
        check_mission_stop(self._node)
        if not self._gripper_client.service_is_ready():
            return SkillResult.fail('set_gripper service not ready')
        req = SetBool.Request()
        req.data = open
        return wait_future(self._node,
                           self._gripper_client.call_async(req), timeout=timeout)

    def emergency_stop(self) -> SkillResult:
        return SkillResult.ok()
