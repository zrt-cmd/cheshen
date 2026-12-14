"""ExploreSkill：物品探索搜索能力封装（矩形四边闭环 FSM + 边走边 YOLO + 检出暂停续搜）。

设计（docs/01_技术方案.md §4.3 / §5.1）：
- 车沿 1.8×1.35m 领区四边闭环走一圈（北→东→南→西），边走边实时 YOLO(`/cube_detector/detect`)。
- 检出未见 `delivered` 的物品 → 置 PAUSED_TARGET（停 cmd_vel）→ detect_cb 上报给调用方
  （抓取节点/状态机），调用方可取反投影后的 base_link 位再抓。
- resume 从断点续走；4 段走完仍未找齐且 loops_reverse 时反向再绕一圈 → FINISHED。

接口：set_path() 初始化；tick() 由节点周期驱动；pause()/resume()/stop()；
      检出后置 PAUSED，调用方处理完调 resume() 续走。
"""
import math
import time

from . import rect_plan


class ExploreSkill:
    ST_IDLE = 'IDLE'
    ST_MOVING = 'MOVING_EDGE'      # 沿当前边行走 + 边走边检测
    ST_PAUSED = 'PAUSED_TARGET'     # 检出目标，停车等待
    ST_FINISHED = 'FINISHED'        # 全部走完 / 满 max_targets

    _TURN_K = 1.5                   # 航向 P（朝目标点转向）

    def __init__(self, node):
        self._node = node
        self._odom = None
        from geometry_msgs.msg import Twist
        self._Twist = Twist
        self.cmd_pub = None
        self.status_cb = None        # fn(str) 状态
        self.detect_cb = None        # 检出回调 fn(det:dict) -> None

        # 配置（configure 注入 / set_config）
        self.vx_max = 0.10
        self.wz_max = 0.6
        self.yaw_tol = math.radians(2.0)
        self.max_targets = 3
        self.loops_reverse = True
        self.detect_fn = None       # fn()->dict|None：每次 tick 调用的 YOLO 检出
        self._way_tol = 0.05

        # 运行状态
        self.state = self.ST_IDLE
        self._edges = []             # [(p0,p1), ...]
        self._edge_idx = 0
        self._targets = []           # delivered id 列表（去重）
        self._pause_reason = ''

    # ---------- 配置 ----------
    def configure(self, *, vx_max=0.10, wz_max=0.6, yaw_tol_deg=2.0,
                  max_targets=3, loops_reverse=True, waypoint_tol_m=0.05):
        self.vx_max = float(vx_max)
        self.wz_max = float(wz_max)
        self.yaw_tol = math.radians(float(yaw_tol_deg))
        self.max_targets = int(max_targets)
        self.loops_reverse = bool(loops_reverse)
        self._way_tol = float(waypoint_tol_m)

    def set_path(self, origin_x, origin_y, length, width, start_yaw=0.0):
        """据矩形参数生成四边闭环路径（顺时针），并初始化 FSM。"""
        poly = rect_plan.plan_rect_polygon(origin_x, origin_y, length, width, start_yaw)
        self._edges = rect_plan.four_edges(poly)
        self._edge_idx = 0
        self.state = self.ST_MOVING

    def set_detector(self, fn):
        """注入检出函数。fn() -> dict|None；dict 可含 'id'（delivered 去重）与 'bbox'。"""
        self.detect_fn = fn

    # ---------- 传感器 ----------
    def update_odom(self, odom):
        self._odom = odom

    def pose(self):
        if self._odom is None:
            return None
        p = self._odom.pose.pose
        return p.position.x, p.position.y, self._yaw_from_quat(p.orientation)

    @staticmethod
    def _yaw_from_quat(q):
        sin = 2.0 * (q.w * q.z + q.x * q.y)
        cos = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(sin, cos)

    # ---------- 暂停 / 续搜 / 停止 ----------
    def pause(self, reason='external'):
        if self.state == self.ST_MOVING or self.state == self.ST_PAUSED:
            self.state = self.ST_PAUSED
            self._pause_reason = reason
            self._stop()
            self._log(f'PAUSED reason={reason}')

    def resume(self):
        if self.state != self.ST_PAUSED:
            return
        self.state = self.ST_MOVING
        self._log(f'RESUME edge={self._edge_idx + 1}/{len(self._edges)}')

    def stop(self):
        self.state = self.ST_IDLE
        self._stop()
        self._log('STOP')

    def finished(self):
        return self.state == self.ST_FINISHED

    # ---------- 主 tick ----------
    def tick(self):
        if self.state == self.ST_MOVING:
            self._tick_moving()

    def _tick_moving(self):
        # 边走边检（检出优先）
        det = self._detect()
        if det is not None:
            self.deliver_found(det)
            return
        # 移动：当前边 from->to
        if self._edge_idx >= len(self._edges):
            self._maybe_loop_reverse()
            return
        (fx, fy), (tx, ty) = self._edges[self._edge_idx]
        pose = self.pose()
        if pose is None:
            self._stop()
            return
        x, y, yaw = pose
        dx, dy = tx - x, ty - y
        dist = math.hypot(dx, dy)
        if dist < self._way_tol:
            self._edge_idx += 1
            if self._edge_idx >= len(self._edges):
                self._maybe_loop_reverse()
            else:
                self._log(f'EDGE {self._edge_idx + 1}/{len(self._edges)}')
            return
        des_ang = math.atan2(dy, dx)
        e_yaw = self._wrap(des_ang - yaw)
        self._send(self.vx_max, 0.0, max(-self.wz_max, min(self.wz_max, self._TURN_K * e_yaw)))

    def _maybe_loop_reverse(self):
        if self.loops_reverse and len(self._targets) < self.max_targets:
            self._edges = rect_plan.reverse_edges(self._edges)
            self._edge_idx = 0
            self._log('REVERSE')
        else:
            self.state = self.ST_FINISHED
            self._stop()
            self._log(f'FINISHED found={len(self._targets)}')

    def _detect(self):
        if self.detect_fn is None:
            return None
        try:
            return self.detect_fn()
        except Exception as e:
            self._node.get_logger().warn(f'[explore] detect 异常: {e}')
            return None

    def deliver_found(self, det):
        """检出命中：按 id 去重 → 置 PAUSED → detect_cb 上报给调用方。"""
        tag = det.get('id')
        if tag is not None and tag in self._targets:
            return
        if tag is None:
            tag = len(self._targets)
        self._targets.append(tag)
        self.pause('target')
        if self.detect_cb is not None:
            self.detect_cb(det)

    # ---------- cmd_vel / 状态 ----------
    def _send(self, vx, vy, wz):
        if self._Twist is None:
            return
        t = self._Twist()
        t.linear.x = float(vx); t.linear.y = float(vy); t.angular.z = float(wz)
        if self.cmd_pub is not None:
            self.cmd_pub.publish(t)

    def _stop(self):
        self._send(0.0, 0.0, 0.0)

    def _log(self, s):
        self._node.get_logger().info(f'[explore] {s}')

    @staticmethod
    def _wrap(a):
        while a > math.pi: a -= 2 * math.pi
        while a < -math.pi: a += 2 * math.pi
        return a