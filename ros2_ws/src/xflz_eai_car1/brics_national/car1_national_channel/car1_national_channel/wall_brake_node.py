"""雷达墙距刹车 + 开口判定 + 90° 转向循环节点（M2b）。

只靠激光雷达循环执行：前进逼近墙 → 方正刹停 → 小幅修航向 → 判左右开口 →
朝开口原地转 90°（EKF yaw 闭环）→ 继续逼近；直到**两侧都是开口**（到达最终
目的地）或**两侧都是墙**（死胡同）停止。与 channel_nav 的 7 步窄道 FSM 无关，
可单独 launch / 单独测。

技术方案见 docs/01_技术方案.md §4.2.2；验证见 docs/03_测试验证.md M2b；
推荐参数见 docs/02_接口与消息定义.md §2.6。

目标墙（target_wall）：
  front —— 车头正对前墙，直行逼近；停判据：前墙垂距 ≤ target_dist
  left  —— 车头朝向不变，向左横移贴左墙
  right —— 车头朝向不变，向右横移贴右墙

停止条件**只由开口判定决定**（`opening_side`）：
  两侧都开口 → dest（到达最终目的地，直行中即停）
  两侧都是墙 → dead_end（死胡同）
  一侧开口   → 朝该侧原地转 turn_angle_deg 度，回 APPROACH 继续循环
  前方无墙   → **不停止**，继续直行找墙

front 直行时的横向防护（front_lateral_mode）：
  auto  —— 自适应居中：按左右墙距离自动判断。两侧都是通道墙（left+right ≤
           corridor_width_m+tol）→ 居中；只有一侧像通道墙 → 不横移（保守，
           避免往空的一侧冲）；都不像 → 不横移。带中值滤波 + 模式迟滞抗抖。
  fixed —— 贴指定侧墙（front_ref_side）保持 side_follow_m。
  off   —— 纯直行不横移。

全过程闭环对齐：直行/横移同时用墙线拟合修航向（对准），横向用垂距 P 逼近。
停稳后测量最终垂距与倾角，判定是否「横平竖直」（距离 + 角度双容差）。

坐标：/scan 的 frame 是 laser_link，相对 base_link 仅平移无旋转 → 激光系轴向
== 车体系（x 前、y 左），墙线角度可直接当车体航向误差。target_dist 为**雷达
到墙的原始垂距**（不做前向偏移换算）。

接口：
  订阅 /scan(LaserScan, SensorDataQoS)、/odometry/filtered(Odometry)
  发布 <cmd_topic>(Twist, 默认 /controller/cmd_vel)、/wall_brake/status(String)、
       /wall_brake/result(String)、/wall_brake/pass(Bool)
  服务 /wall_brake/start(Trigger)、/wall_brake/stop(Trigger)
"""
import math
import statistics

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, ReliabilityPolicy
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist

from car1_national_channel import wall_utils

# ---- 控制常量（多数进 config/wall_brake.yaml，此处为默认/回退）----
DEFAULTS = dict(
    target_wall='front',        # front | left | right
    approach_v=0.10,            # 逼近速度上限 (m/s)
    target_dist=0.08,           # 目标垂距：雷达到墙 (m)
    dist_tol=0.03,              # 距离容差 (m)
    angle_tol_deg=5.0,          # 方正角容差 (deg)
    cmd_topic='/controller/cmd_vel',
    vx_max=0.30,                # 安全上限
    vy_max=0.30,
    wz_max=0.8,
    gain_yaw=2.0,
    gain_lat=1.5,
    yaw_lpf_alpha=0.3,          # 航向一阶低通系数（1=不滤波；越小越平滑、滞后越大）
    yaw_deadband_deg=0.5,       # 航向死区(deg)：|tilt|<死区不修，防零点附近来回蹭
    # 前墙直行时的横向防护
    front_lateral_mode='auto',  # auto=自适应居中 | fixed=贴指定侧墙 | off=不横移
    corridor_width_m=0.45,      # 通道标称宽(m，雷达口径)：居中目标=各半宽
    width_tol_m=0.15,           # 通道判据容差(m)：left+right ≤ width+tol 才算通道
    side_filter_n=3,            # 侧墙距离中值滤波帧数（抗"短暂张开"误判）
    mode_hysteresis_n=3,        # 切模式需连续一致帧数（迟滞，防抖）
    # fixed 模式用：
    front_ref_side='right',     # 参照侧墙：left | right
    side_follow_m=0.20,         # 参照侧墙目标距离(m，雷达口径)
    # 共用：
    gain_side=0.5,              # 横向 P
    safety_v_cap=0.15,          # 靠近前方墙时的横向速度上限(m/s)
    # 到达前墙后：判开口 + EKF 闭环原地转 90°（turn_to_opening=false 则只测前墙）
    turn_to_opening=True,       # 是否在到位后判开口并转向
    opening_m=0.50,             # 侧墙距 > 此值即判为开口(m)
    turn_angle_deg=90.0,        # 转向角(deg)：左开 +，右开 -
    turn_tol_deg=3.0,           # 转向到位容差(deg)
    turn_gain=1.5,              # 转向 P（yaw 误差 → wz）
    turn_wz_max=0.6,            # 转向角速度上限(rad/s)
    sense_window_s=1.0,         # 判开口的测量窗口(s)
    max_cycles=20,              # 循环上限（逼近→判开口→转90°，防无限绕）
    # 到位后原地小幅修航向（只修小角度，绝不做大角度原地转）
    trim_heading=True,          # 是否在停稳后小幅修航向
    trim_max_deg=8.0,           # 允许修的最大初始倾角；超过则放弃（防大角度原地转）
    trim_tol_deg=1.0,           # 修到多少度以内即停
    trim_gain=1.2,              # 修正 P
    trim_wz_max=0.25,           # 修正角速度上限(rad/s)，压得很低=慢速微调
    trim_max_time_s=6.0,        # 单次修正最长时间
    trim_net_max_deg=10.0,      # 安全门：EKF 净转超此值即判激光不可信→不合格（防大角度原地转）
    brake_band_m=0.20,          # 前墙软停带宽
    v_min=0.03,                 # 前墙最低前进速度
    decel_margin_m=0.015,       # 停判据减速余量（实测标定：0.015→停在 target 附近）
    settle_s=1.5,               # 停稳等待
    measure_window_s=0.5,       # 测量取中位数窗口
    scan_timeout_s=0.3,         # /scan 超时（安全停车）
    fit_fail_limit=10,          # 连续拟合失败上限（→ FAIL）
    front_sector_deg=35.0,      # 前墙取点扇区 ±(deg)；近距(≤0.1m)需要足够点算倾角
    front_core_deg=5.0,         # 正前方窄波束 ±(deg)，估前墙前向距离 D_core
    front_x_band_m=0.08,        # 只留 x 在 D_core±band 的点（滤侧墙；前墙 x≈常数）
    fit_range_pad=3.0,          # 拟合 range_max = target_dist + pad（需覆盖起步距离）
    front_max_range_m=10.0,     # 前墙拟合量程上限(m)：前墙比这更远时视为"前方无墙"
    stop_on_both_open=True,     # 直行中两侧都开口 → 立即停止（＝到达目的地）
    retract_arm=False,
    log_period_s=0.5,
)

# 穿墙前机械臂防撞收起姿态（ID0-5 = arm_joint1-5 + gripper），仅在 retract_arm 时发
ARM_RETRACT_PWM = [1500, 1000, 2400, 2100, 1500, 1500]

FRONT, LEFT, RIGHT = 'front', 'left', 'right'

# 侧墙拟合量程（走廊/窄道侧墙都在几米内；只取近侧，避免远处杂点）
SIDE_FIT_RANGE = 3.0


# ======================================================================
# 纯函数（无 ROS 依赖，可离线单测）
# ======================================================================
def wall_measure(scan, p):
    """从 LaserScan 测目标墙。返回 (dist, tilt, n)，失败 (None, None, 0)。

    - front：front_dist_tilt 转置拟合 → dist 垂距、tilt 倾角（0=方正）
    - left/right：side_dist 拟合 → dist 垂距（已转正）、angle 线角度（=-车体偏航）
      统一把 tilt 定义为「车体偏航 ψ」的正比量，便于 evaluate/闭环同口径：
        前墙：tilt = +ψ ；侧墙：tilt = -line_angle = +ψ
    """
    rmax = max(p['target_dist'] + p['fit_range_pad'], p['front_max_range_m'])
    if p['target_wall'] == FRONT:
        dist, tilt, n = wall_utils.front_dist_tilt(
            scan.ranges, scan.angle_min, scan.angle_increment,
            lo_deg=-p['front_sector_deg'], hi_deg=p['front_sector_deg'],
            range_max=rmax, core_deg=p['front_core_deg'],
            x_band_m=p['front_x_band_m'])
        return dist, tilt, n
    side = p['target_wall']
    dist, ang, n = wall_utils.side_dist(
        scan.ranges, scan.angle_min, scan.angle_increment, side, range_max=rmax)
    if dist is None:
        return None, None, 0
    return dist, -ang, n


def side_clearance(scan, side):
    """指定侧墙到车的垂距（雷达口径，已转正）。测不到为 None。"""
    d, _ang, _n = wall_utils.side_dist(
        scan.ranges, scan.angle_min, scan.angle_increment, side, range_max=SIDE_FIT_RANGE)
    return d


def brake_command(target_wall, dist, tilt, p):
    """按目标墙算 (vx, vy, wz)。

    tilt 统一为「车体偏航 ψ」的正比量（前墙 tilt=+ψ；侧墙由 wall_measure 转成 +ψ）。
    任意模式，航向都用 wz = -gain_yaw*tilt 把 ψ 压回 0。
      front：tilt 来自前墙线；left/right：tilt 来自侧墙线。
    （曾在侧墙模式误用 +gain_yaw*tilt → 正反馈越转越歪，已修正为 -）

    航向死区 yaw_deadband_deg：|tilt| 小于它时判为已对准，wz=0，
    避免纯 P 在零点附近跟着测量噪声来回蹭（实测 tilt σ≈0.9°）。
    """
    tilt_eff = _deadband(tilt, p['yaw_deadband_deg'])
    wz = 0.0
    if tilt_eff is not None and tilt_eff != 0.0:
        wz = -_clamp(p['gain_yaw'] * tilt_eff, p['wz_max'])

    if target_wall == FRONT:
        vx = _ramp_vx(dist, p)
        return vx, 0.0, wz

    e_lat = dist - p['target_dist']      # >0 离墙远
    vy = _clamp(p['gain_lat'] * e_lat, p['vy_max'])
    if target_wall == RIGHT:
        vy = -vy
    return 0.0, vy, wz


def front_lateral_cmd(side_near, front_dist, p):
    """单墙跟随（fixed 模式）：贴着**指定的参照侧墙**保持 side_follow_m。"""
    if side_near is None:
        return 0.0
    v_cap = _approach_v_cap(front_dist, p)
    e = side_near - p['side_follow_m']            # >0 离参照墙远
    v = _clamp(p['gain_side'] * e, v_cap)
    if p['front_ref_side'] == RIGHT:
        v = -v                                    # 参照右墙：离远 → 向右(负)
    return v


def _approach_v_cap(front_dist, p):
    """逼近前墙时压低横向速度（防侧碰）：进入 brake_band → 限到 safety_v_cap。"""
    if front_dist is not None and front_dist < p['target_dist'] + p['brake_band_m']:
        return min(p['vy_max'], p['safety_v_cap'])
    return p['vy_max']


def corridor_mode(left, right, p):
    """按左右侧墙判断当前是哪种横向策略。

    通道判据用 **left + right**：该量与车的横向位置无关（居中 0.225+0.225=0.45，
    偏左 0.15+0.30=0.45），故比单侧距离更能稳定地区分"真在 0.45m 通道里"和
    "一侧是开口/开阔"。

      'center' —— 两侧都是通道墙（和 ≤ width+tol）→ 自适应居中
      'wall'   —— 只有一侧像通道墙（另一侧缺失/远）→ 不横移（保守）
      'open'   —— 都不像（和过大、或都缺失）→ 不横移，只走直线

    第三返回值是判定为通道墙的那一侧（'left'|'right'|None）。
    """
    w = p['corridor_width_m']
    far = w + p['width_tol_m']          # 单侧"像通道墙"的量程上限
    lim = w + p['width_tol_m']          # 两侧和的上限
    l_ok = left is not None and left <= far
    r_ok = right is not None and right <= far
    if l_ok and r_ok and (left + right) <= lim:
        return 'center', 0.0, None
    if l_ok and not r_ok:
        return 'wall', 0.0, LEFT
    if r_ok and not l_ok:
        return 'wall', 0.0, RIGHT
    return 'open', 0.0, None


def corridor_lateral_cmd(mode, side, left, right, front_dist, p):
    """自适应居中的横向速度 vy（+y 向左）。

    只有 'center'（两侧都确认是通道墙）才横移；'wall'（单侧）与 'open' 一律
    不横移、只直行——保守策略：宁可不管，也不去追一面可能不存在的墙。
      center：车偏左(left 小) → 向右(负 vy)。vy ∝ (left - right)/2，
              即让两侧各占一半 → 车居中。

    注：mode 是**迟滞锁定**的，可能比其依据的一帧数据活得久（上一帧 center、
    本帧一侧丢失）→ 必须再校验两侧都为真值，否则不横移（防 None 相减崩溃）。
    """
    if mode != 'center' or left is None or right is None:
        return 0.0
    v_cap = _approach_v_cap(front_dist, p)
    e = (left - right) / 2.0            # >0 车偏左
    return _clamp(p['gain_side'] * e, v_cap)


def opening_side(left, right, p):
    """到达前墙后判定左右哪边是开口（侧墙距 > opening_m 视为开口）。

    返回 (decision, detail)：
      'left'      —— 左侧是开口 → 应原地左转
      'right'     —— 右侧是开口 → 应原地右转
      'dest'      —— 两侧都是开口 → 到达最终目的地（停止，不转）
      'dead_end'  —— 两侧都是墙 → 死胡同（停止，不转）

    **None（该侧量程内没测到墙）按"开口"处理**：若该侧真有 <opening_m 的近墙，
    激光必能测到并拟合成功；测不到正说明这一侧是开口/开阔（或墙在量程外）。
    """
    om = p['opening_m']

    def state(x):
        return 'open' if (x is None or x > om) else 'wall'

    ls, rs = state(left), state(right)
    lstr = 'open(无墙)' if left is None else f'{left:.2f}'
    rstr = 'open(无墙)' if right is None else f'{right:.2f}'
    detail = f'left={lstr} right={rstr} (opening_m={om:.2f})'

    if ls == 'open' and rs == 'open':
        return 'dest', detail
    if ls == 'wall' and rs == 'wall':
        return 'dead_end', detail
    if ls == 'open':
        return 'left', detail
    return 'right', detail


def turn_target_yaw(yaw0, decision, p):
    """按开口方向算目标 yaw：左开 → +90°(逆时针)，右开 → -90°(顺时针)。"""
    ang = math.radians(p['turn_angle_deg'])
    if decision == 'left':
        return _wrap(yaw0 + ang)
    if decision == 'right':
        return _wrap(yaw0 - ang)
    return yaw0


def _wrap(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


def _ramp_vx(dist, p):
    """前墙软停：dist 越近 vx 越小，但不低于 v_min。dist=None → 全速收窄上限。"""
    if dist is None:
        return min(p['approach_v'], p['vx_max'])
    ratio = (dist - p['target_dist']) / p['brake_band_m']
    ratio = max(0.0, min(1.0, ratio))
    v = max(p['v_min'], p['approach_v'] * ratio)
    return min(v, p['vx_max'])


def evaluate(dist, tilt, p):
    """判定是否「横平竖直」。返回 (ok, dist_err_m, tilt_deg)。"""
    if dist is None or tilt is None:
        return False, None, None
    dist_err = dist - p['target_dist']
    tilt_deg = math.degrees(tilt)
    ok = (abs(dist_err) <= p['dist_tol']
          and abs(tilt_deg) <= p['angle_tol_deg'])
    return ok, dist_err, tilt_deg


def _clamp(v, lim):
    return max(-lim, min(lim, v))


def _deadband(tilt, dead_deg):
    """航向死区（度）：|tilt| < 死区 → 返回 0（判为已对准）；None 透传。"""
    if tilt is None:
        return None
    if abs(tilt) < math.radians(dead_deg):
        return 0.0
    return tilt


# ======================================================================
# ROS 节点
# ======================================================================
class WallBrakeNode(Node):
    def __init__(self):
        super().__init__('wall_brake_node')

        for k, v in DEFAULTS.items():
            self.declare_parameter(k, v)
        self.p = {k: self.get_parameter(k).value for k in DEFAULTS}
        # 类型归一（launch 传入可能为 str）
        str_keys = ('target_wall', 'cmd_topic', 'front_ref_side', 'front_lateral_mode')
        for k in str_keys:
            self.p[k] = str(self.p[k]).strip().lower()
        for k in DEFAULTS:
            if k not in str_keys:
                self.p[k] = float(self.p[k])
        if self.p['target_wall'] not in (FRONT, LEFT, RIGHT):
            self.get_logger().warn(
                f"target_wall={self.p['target_wall']} 非法，回退 front")
            self.p['target_wall'] = FRONT
        if self.p['front_ref_side'] not in (LEFT, RIGHT):
            self.get_logger().warn(
                f"front_ref_side={self.p['front_ref_side']} 非法，回退 right")
            self.p['front_ref_side'] = RIGHT
        if self.p['front_lateral_mode'] not in ('auto', 'fixed', 'off'):
            self.get_logger().warn(
                f"front_lateral_mode={self.p['front_lateral_mode']} 非法，回退 auto")
            self.p['front_lateral_mode'] = 'auto'

        self._scan = None
        self._scan_t = None
        self._running = False
        self._phase = 'IDLE'
        self._fit_fail = 0
        self._settle_until = 0.0
        self._measure_until = 0.0
        self._measure_samples = []      # (dist, tilt)
        self._tilt_lpf = None           # 航向低通状态
        self._side_buf = []             # 侧墙距离中值滤波窗
        self._lat_mode = None           # 当前横向模式（迟滞后的稳定值）
        self._lat_pending = None        # 待切换模式
        self._lat_pending_n = 0         # 待切换模式连续计数
        self._turn_target = None        # 转向目标 yaw（EKF 闭环）
        self._yaw0 = None               # 转向起始 yaw
        self._opening = None            # 开口判定结果
        self._turn_samples = []         # 转向到位后的 yaw 样本（取中位数）
        self._turn_until = 0.0
        self._cycle = 1
        self._trim_yaw0 = None          # TRIM 起始 yaw（安全门用）
        self._trim_deadline = 0.0
        self._trim_gave_up = False
        self._last_log = 0.0

        self.lidar_sub = self.create_subscription(
            LaserScan, '/scan', self._scan_cb, qos_profile_sensor_data)
        self.odom_sub = self.create_subscription(
            Odometry, '/odometry/filtered', self._odom_cb, 10)

        self.cmd_pub = self.create_publisher(Twist, self.p['cmd_topic'], 1)
        self.status_pub = self.create_publisher(String, '/wall_brake/status', 10)
        # result/pass 用 transient_local：晚订阅也能拿到最终判定
        latched = QoSProfile(depth=1,
                             durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.result_pub = self.create_publisher(String, '/wall_brake/result', latched)
        self.pass_pub = self.create_publisher(Bool, '/wall_brake/pass', latched)

        self.start_srv = self.create_service(
            Trigger, '/wall_brake/start', self._start_cb)
        self.stop_srv = self.create_service(
            Trigger, '/wall_brake/stop', self._stop_cb)

        self.get_logger().info(
            f"wall_brake 就绪。target_wall={self.p['target_wall']} "
            f"approach_v={self.p['approach_v']} target_dist={self.p['target_dist']} "
            f"tol(dist/ang)={self.p['dist_tol']}/{self.p['angle_tol_deg']} "
            f"cmd_topic={self.p['cmd_topic']}")

    # ---------------- 回调 ----------------
    def _scan_cb(self, msg):
        self._scan = msg
        self._scan_t = self.get_clock().now().nanoseconds * 1e-9

    def _odom_cb(self, msg):
        self._odom = msg

    # ---------------- 服务 ----------------
    def _start_cb(self, request, response):
        if self._running:
            response.success = False
            response.message = 'already running'
            return response
        self._running = True
        self._cycle = 1
        self._fit_fail = 0
        self._measure_samples = []
        self._turn_target = None
        self._yaw0 = None
        self._opening = None
        self._turn_samples = []
        self._start_approach()
        self._sense_buf = {'left': [], 'right': []}
        self._sense_until = 0.0
        self._turn_until = 0.0
        self._publish_status('APPROACH')
        self.get_logger().info('wall_brake start')
        if self.p['retract_arm']:
            self._retract_arm()
        response.success = True
        response.message = 'started'
        return response

    def _stop_cb(self, request, response):
        self._running = False
        self._phase = 'IDLE'
        self._send_cmd(0.0, 0.0, 0.0)
        self._publish_status('STOPPED')
        self.get_logger().info('wall_brake stop（停车）')
        response.success = True
        response.message = 'stopped'
        return response

    # ---------------- 主循环 ----------------
    def run(self):
        self.create_timer(0.05, self._tick)

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _lateral(self, now, front_dist, vy_default):
        """算前墙直行的横向 vy。auto=自适应居中，fixed=贴指定侧墙。

        侧墙先中值滤波；auto 模式的通道判据带迟滞（连续 mode_hysteresis_n 帧
        一致才切模式），防"短暂两侧都张开"造成模式抖动。
        """
        mode = self.p['front_lateral_mode']
        if mode == 'fixed':
            s = self._filt_side(side_clearance(self._scan, self.p['front_ref_side']))
            return front_lateral_cmd(s, front_dist, self.p)

        # auto
        left = self._filt_side(side_clearance(self._scan, LEFT))
        right = self._filt_side(side_clearance(self._scan, RIGHT))
        m, _v, side = corridor_mode(left, right, self.p)
        # 迟滞：候选模式需连续 N 帧一致才生效
        if m == self._lat_mode:
            self._lat_pending = None
            self._lat_pending_n = 0
        else:
            if m == self._lat_pending:
                self._lat_pending_n += 1
            else:
                self._lat_pending = m
                self._lat_pending_n = 1
            if self._lat_pending_n >= int(self.p['mode_hysteresis_n']):
                self._lat_mode = m
                self._lat_pending = None
                self._lat_pending_n = 0
        eff = self._lat_mode if self._lat_mode is not None else m
        return corridor_lateral_cmd(eff, side, left, right, front_dist, self.p)


    def _current_yaw(self):
        """从 /odometry/filtered 读 yaw（EKF 航向）。无里程计返回 None。"""
        if self._odom is None:
            return None
        q = self._odom.pose.pose.orientation
        sin = 2.0 * (q.w * q.z + q.x * q.y)
        cos = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(sin, cos)

    def _filt_side(self, val):
        """侧墙距离中值滤波（滑动窗 side_filter_n）。None 不入窗、返回 None。"""
        if val is None:
            return None
        n = int(self.p['side_filter_n'])
        if n <= 1:
            return val
        self._side_buf.append(val)
        if len(self._side_buf) > n:
            self._side_buf.pop(0)
        return float(statistics.median(self._side_buf))

    def _filt_tilt(self, tilt):
        """航向 tilt 一阶低通（EMA）：y = α·tilt + (1-α)·y_prev。

        实测航向抖动是**低频相关型**（帧间跳变 0.19° ≪ 白噪声 1.32°），中值
        滤波基本无效；低通才压得下。α=1 直通不滤波，越小越平滑（滞后越大）。
        None 不更新状态、返回上次值（保持）。
        """
        if tilt is None:
            return self._tilt_lpf
        a = float(self.p['yaw_lpf_alpha'])
        if a >= 1.0 or self._tilt_lpf is None:
            self._tilt_lpf = tilt
        else:
            self._tilt_lpf = a * tilt + (1.0 - a) * self._tilt_lpf
        return self._tilt_lpf

    def _scan_fresh(self):
        if self._scan is None or self._scan_t is None:
            return False
        return (self._now() - self._scan_t) <= self.p['scan_timeout_s']

    def _tick(self):
        if not self._running:
            return
        now = self._now()

        # 安全：/scan 超时 → 停车 + FAIL
        if not self._scan_fresh():
            self._send_cmd(0.0, 0.0, 0.0)
            self._publish_status('SCAN_TIMEOUT')
            self._fail('scan timeout / stale')
            return

        dist, tilt, n = wall_measure(self._scan, self.p)
        tilt = self._filt_tilt(tilt)     # 航向中值滤波（压测量噪声）

        if self._phase == 'APPROACH':
            # 直行时判开口：两侧都开口 → 到达最终目的地，立刻停止
            # （放在 dist is None 之前：前方无墙 + 两侧都开 = 确定到目的地）
            if self.p['target_wall'] == FRONT and self.p['stop_on_both_open']:
                sl = side_clearance(self._scan, LEFT)
                sr = side_clearance(self._scan, RIGHT)
                if opening_side(sl, sr, self.p)[0] == 'dest':
                    self._opening = 'dest'
                    self._send_cmd(0.0, 0.0, 0.0)
                    self._finish_turn('dest', '直行中两侧都开口 → 到达最终目的地')
                    return
            if dist is None:
                # 前方还没看到墙（或墙在量程外）→ 继续直行找墙，**不停止**
                self._fit_fail += 1
                self._send_cmd(self.p['approach_v'], 0.0, 0.0)
                self._publish_status('NO_WALL_AHEAD')
                if self._fit_fail >= int(self.p['fit_fail_limit']):
                    self._maybe_log(now, f'NO_WALL_AHEAD x{self._fit_fail} → 继续直行找墙')
                    self._fit_fail = 0
                return
            self._fit_fail = 0
            vx, vy, wz = brake_command(self.p['target_wall'], dist, tilt, self.p)
            # 前墙直行：横向防护（自适应居中 / fixed 贴墙 / off 不横移）
            if self.p['target_wall'] == FRONT and self.p['front_lateral_mode'] != 'off':
                vy = self._lateral(now, dist, vy)
            self._send_cmd(vx, vy, wz)
            self._maybe_log(now, f'APPROACH dist={dist:.3f} tilt={math.degrees(tilt):+.1f}deg '
                                 f'mode={self._lat_mode} cmd=({vx:+.3f},{vy:+.3f},{wz:+.3f})')
            if dist <= self.p['target_dist'] + self.p['decel_margin_m']:
                self._send_cmd(0.0, 0.0, 0.0)
                self._phase = 'SETTLE'
                self._settle_until = now + self.p['settle_s']
                self._publish_status('SETTLE')

        elif self._phase == 'SETTLE':
            self._send_cmd(0.0, 0.0, 0.0)
            if now >= self._settle_until:
                self._measure_samples = []
                if self.p['trim_heading']:
                    # 停稳后先小幅修航向（只修小角度）
                    self._trim_yaw0 = self._current_yaw()
                    self._trim_deadline = now + self.p['trim_max_time_s']
                    self._trim_gave_up = False
                    self._phase = 'TRIM'
                    self._publish_status('TRIM')
                else:
                    self._phase = 'MEASURE'
                    self._measure_until = now + self.p['measure_window_s']
                    self._publish_status('MEASURE')

        elif self._phase == 'TRIM':
            # 原地小幅修航向：只用激光 tilt 闭环，限幅很小；超范围/超时则放弃
            if tilt is None:
                self._send_cmd(0.0, 0.0, 0.0)
                self._phase = 'MEASURE'
                self._measure_until = now + self.p['measure_window_s']
                self._publish_status('MEASURE')
                return
            tdeg = abs(math.degrees(tilt))
            if tdeg <= self.p['trim_tol_deg']:
                self._send_cmd(0.0, 0.0, 0.0)
                self._phase = 'MEASURE'
                self._measure_until = now + self.p['measure_window_s']
                self._publish_status('MEASURE')
                self.get_logger().info(
                    f'[trim] 修到 {math.degrees(tilt):+.1f}°（容差 {self.p["trim_tol_deg"]}°）→ 测量')
            elif tdeg > self.p['trim_max_deg']:
                self._send_cmd(0.0, 0.0, 0.0)
                self._trim_gave_up = True
                self._phase = 'MEASURE'
                self._measure_until = now + self.p['measure_window_s']
                self._publish_status('MEASURE')
                self.get_logger().warn(
                    f'[trim] 倾角 {math.degrees(tilt):+.1f}° 超过 {self.p["trim_max_deg"]}° '
                    f'→ 放弃修正（不做大角度原地转）')
            elif now >= self._trim_deadline:
                self._send_cmd(0.0, 0.0, 0.0)
                self._trim_gave_up = True
                self._phase = 'MEASURE'
                self._measure_until = now + self.p['measure_window_s']
                self._publish_status('MEASURE')
                self.get_logger().warn('[trim] 超时 → 放弃修正')
            else:
                # 修航向：tilt=+ψ 表示 ψ>0，需 wz<0 回正 → wz = -gain*tilt
                wz = _clamp(-self.p['trim_gain'] * tilt, self.p['trim_wz_max'])
                self._send_cmd(0.0, 0.0, wz)
                self._maybe_log(now, f'TRIM tilt={math.degrees(tilt):+.1f}deg wz={wz:+.3f}')

        elif self._phase == 'MEASURE':
            self._send_cmd(0.0, 0.0, 0.0)
            if dist is not None:
                self._measure_samples.append((dist, tilt))
            if now >= self._measure_until:
                self._finish()

        elif self._phase == 'SENSE':
            # 已在前墙停稳，判左右开口（多帧取中位数，抗单帧噪声）
            self._send_cmd(0.0, 0.0, 0.0)
            sl = side_clearance(self._scan, LEFT)
            sr = side_clearance(self._scan, RIGHT)
            if sl is not None:
                self._sense_buf['left'].append(sl)
            if sr is not None:
                self._sense_buf['right'].append(sr)
            if now >= self._sense_until:
                left = statistics.median(self._sense_buf['left']) \
                    if self._sense_buf['left'] else None
                right = statistics.median(self._sense_buf['right']) \
                    if self._sense_buf['right'] else None
                decision, detail = opening_side(left, right, self.p)
                self._opening = decision
                self.get_logger().info(f'[opening] {decision}  {detail}')
                if decision in ('left', 'right'):
                    yaw0 = self._current_yaw()
                    if yaw0 is None:
                        self._fail('no /odometry/filtered yaw for turn')
                        return
                    self._yaw0 = yaw0
                    self._turn_target = turn_target_yaw(yaw0, decision, self.p)
                    self._phase = 'ROTATE'
                    self._publish_status('ROTATE')
                    self.get_logger().info(
                        f'[turn] {decision}开口 → 目标 yaw={math.degrees(self._turn_target):+.1f}° '
                        f'(起始 {math.degrees(yaw0):+.1f}°)')
                else:
                    # dest / dead_end / unknown → 不转，停止并报明原因
                    reasons = {'dest': '两侧都是开口 → 到达最终目的地',
                               'dead_end': '两侧都是墙 → 死胡同',
                               'unknown': '开口证据不足 → 不猜方向'}
                    self._finish_turn(decision, reasons.get(decision, decision))

        elif self._phase == 'ROTATE':
            # EKF yaw 闭环原地转（激光此时几何在变，不可靠，故不用墙线）
            yaw = self._current_yaw()
            if yaw is None:
                self._send_cmd(0.0, 0.0, 0.0)
                if self._fit_fail >= int(self.p['fit_fail_limit']):
                    self._fail('no /odometry/filtered during turn')
                self._fit_fail += 1
                return
            e = _wrap(self._turn_target - yaw)
            if abs(e) <= math.radians(self.p['turn_tol_deg']):
                self._send_cmd(0.0, 0.0, 0.0)
                self._turn_samples = []
                self._turn_until = now + self.p['measure_window_s']
                self._phase = 'HOLD'
                self._publish_status('HOLD')
            else:
                wz = _clamp(self.p['turn_gain'] * e, self.p['turn_wz_max'])
                self._send_cmd(0.0, 0.0, wz)
                self._maybe_log(now, f'ROTATE yaw={math.degrees(yaw):+.1f} '
                                     f'target={math.degrees(self._turn_target):+.1f} '
                                     f'err={math.degrees(e):+.1f}deg wz={wz:+.3f}')

        elif self._phase == 'HOLD':
            # 转到位：取窗口中位数 yaw 记录转向精度，然后**回到循环开头**继续逼近
            self._send_cmd(0.0, 0.0, 0.0)
            yaw = self._current_yaw()
            if yaw is not None:
                self._turn_samples.append(yaw)
            if now >= self._turn_until:
                yaw_fin = statistics.median(self._turn_samples) if self._turn_samples \
                    else self._current_yaw()
                err = math.degrees(abs(_wrap(yaw_fin - self._turn_target))) \
                    if yaw_fin is not None else float('nan')
                res = (f"CYCLE{self._cycle} TURN open={self._opening} "
                       f"yaw={math.degrees(yaw_fin):+.1f} target={math.degrees(self._turn_target):+.1f} "
                       f"err={err:+.1f}deg (tol=±{self.p['turn_tol_deg']})")
                self.result_pub.publish(String(data=res))
                self.get_logger().info(f'[result] {res}')
                if self._cycle >= int(self.p['max_cycles']):
                    self._running = False
                    self.pass_pub.publish(Bool(data=False))
                    self._publish_status('TURN_DONE')
                    self.get_logger().warn(f'达到循环上限 {self._cycle} → 终止')
                    return
                # 继续循环：重新逼近前方的墙
                self._cycle += 1
                self._start_approach()
                self.get_logger().info(f'=== 第 {self._cycle} 圈：重新逼近前方的墙 ===')

    def _start_approach(self):
        """（重）开始一圈：逼近 → 停稳 → 测量 → 判开口。"""
        self._fit_fail = 0
        self._measure_samples = []
        self._tilt_lpf = None
        self._side_buf = []
        self._lat_mode = None
        self._lat_pending = None
        self._lat_pending_n = 0
        self._running = True
        self._trim_yaw0 = None
        self._trim_deadline = 0.0
        self._trim_gave_up = False
        self._phase = 'APPROACH'
        self._publish_status(f'APPROACH_C{self._cycle}')

    def _finish(self):
        """本圈到位：判合格；合格则进入开口判定继续循环，不合格则 FAIL 终止。"""
        self._running = False
        if not self._measure_samples:
            self._fail('no wall measurement during settle')
            return
        dist = statistics.median(s[0] for s in self._measure_samples)
        tilt = statistics.median(s[1] for s in self._measure_samples)
        ok, derr, tdeg = evaluate(dist, tilt, self.p)

        # 安全门：TRIM 若产生"远超允许修正量"的净转动（激光说方正但 EKF 说转了很多）
        # 说明激光 tilt 不可信（如近距离拟合退化）→ 拒绝，不做大角度原地转
        if self.p['trim_heading'] and self._trim_yaw0 is not None:
            ycur = self._current_yaw()
            if ycur is not None:
                net = math.degrees(abs(_wrap(ycur - self._trim_yaw0)))
                if ok and net > self.p['trim_net_max_deg']:
                    ok = False
                    self.get_logger().warn(
                        f'[trim] 安全门触发：EKF 净转 {net:.1f}° > {self.p["trim_net_max_deg"]}° '
                        f'（激光称 {tdeg:+.1f}° 不可信）→ 判不合格')

        self._send_cmd(0.0, 0.0, 0.0)
        res = (f"CYCLE{self._cycle} {'OK' if ok else 'NOT_SQUARE'} "
               f"wall={self.p['target_wall']} "
               f"dist={dist:.3f}m (target={self.p['target_dist']:.3f} err={derr:+.3f}) "
               f"tilt={tdeg:+.1f}deg (tol=±{self.p['angle_tol_deg']})")
        self.result_pub.publish(String(data=res))
        self._publish_status('DONE' if ok else 'FAIL')
        self.get_logger().info(f'[result] {res}')

        if not ok:
            self.pass_pub.publish(Bool(data=False))
            self._phase = 'FAIL'
            self.get_logger().warn('未方正到位 → 终止（不继续循环）')
            return
        if not self.p['turn_to_opening']:
            self.pass_pub.publish(Bool(data=True))
            self._phase = 'HOLD'
            self._publish_status('TURN_DONE')
            return
        # 合格 → 判开口，继续循环
        self._running = True
        self._fit_fail = 0
        self._sense_buf = {'left': [], 'right': []}
        self._sense_until = self._now() + self.p['sense_window_s']
        self._phase = 'SENSE'
        self._publish_status('SENSE')
        self.get_logger().info('已方正到位，开始判左右开口')

    def _finish_turn(self, decision, reason):
        """循环终态：两侧都开（到达目的地）或两侧都堵（死胡同）→ 停车报原因。"""
        self._running = False
        self._send_cmd(0.0, 0.0, 0.0)
        res = f"FINISH opening={decision} cycles={self._cycle} reason={reason}"
        self.result_pub.publish(String(data=res))
        self.pass_pub.publish(Bool(data=(decision == 'dest')))
        self._phase = 'HOLD'
        self._publish_status('TURN_DONE')
        self.get_logger().info(f'[result] {res}  （停车，等下一步指令）')

    def _fail(self, reason):
        self._running = False
        self._send_cmd(0.0, 0.0, 0.0)
        self._phase = 'FAIL'
        self.result_pub.publish(String(data=f'FAIL wall={self.p["target_wall"]} reason={reason}'))
        self.pass_pub.publish(Bool(data=False))
        self._publish_status('FAIL')
        self.get_logger().warn(f'wall_brake FAIL: {reason}')

    def _publish_status(self, s):
        self.status_pub.publish(String(data=s))
        self.get_logger().debug(f'[status] {s}')

    def _maybe_log(self, now, s):
        if now - self._last_log >= self.p['log_period_s']:
            self._last_log = now
            self.get_logger().info(s)

    def _send_cmd(self, vx, vy, wz):
        tw = Twist()
        tw.linear.x = float(vx)
        tw.linear.y = float(vy)
        tw.angular.z = float(wz)
        self.cmd_pub.publish(tw)

    def _retract_arm(self):
        """穿墙/贴墙前把机械臂收到防撞姿态（ID0-5）。失败不阻塞。"""
        try:
            from car1_servo_controller_msgs.msg import ServosPosition, ServoPosition
        except Exception as e:
            self.get_logger().warn(f'ServosPosition 不可用: {e}')
            return
        msg = ServosPosition()
        msg.duration = 1.5
        msg.position_unit = 'pulse'
        for sid, pwm in enumerate(ARM_RETRACT_PWM):
            sv = ServoPosition()
            sv.id = sid
            sv.position = float(pwm)
            msg.position.append(sv)
        pub = self.create_publisher(ServosPosition, '/servo_controller', 10)
        for _ in range(5):
            pub.publish(msg)
        self.create_timer(5.0, lambda: self._destroy_pub(pub))
        self.get_logger().info(f'[arm] 收起防撞 ID0-5 = {ARM_RETRACT_PWM}')

    def _destroy_pub(self, pub):
        try:
            self.destroy_publisher(pub)
        except Exception:
            pass

    def destroy_node(self):
        self._send_cmd(0.0, 0.0, 0.0)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = WallBrakeNode()
    try:
        node.run()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
