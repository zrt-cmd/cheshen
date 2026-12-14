"""Run the original pickup arm stages while keeping the chassis stationary."""

from enum import Enum, auto
from math import isfinite

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from std_srvs.srv import Trigger

from .mission_context import MissionContext
from .skills.arm_skill import ArmSkill, _GRIP_OPEN_PWM, _JOINT_MAP
from .skills.base_skill import MissionStopped
from .skills.cube_skill import CubeClassifySkill, CubeLocateSkill
from .state_machine import OUT_ABORTED, OUT_REDO, OUT_SUCCEEDED, StateMachine, StateSpec
from .states.mission_states import MissionStates
from .utils.yaml_loader import load_config


class Phase(Enum):
    IDLE = auto()
    OBSERVE = auto()
    LOCATE_CUBE = auto()
    CLASSIFY_CUBE = auto()
    GRASP_CUBE = auto()
    LIFT_CUBE = auto()
    RELEASE_CUBE = auto()
    DONE = auto()
    FAILED = auto()
    STOPPED = auto()


_TERMINAL = (Phase.DONE, Phase.FAILED, Phase.STOPPED)


# Samples in base_link: (vision x, vision y, x correction, y correction), meters.
_REACH_SAMPLES = np.array([
    (0.34285, -0.08042, 0.00548, -0.00154),
    (0.33053, -0.01200, -0.00616, 0.00027),
    (0.33122, 0.05122, 0.00458, 0.00085),
])


def _compensated_hover_pose(pose):
    """Interpolate the corrections and fade away from the measured area."""
    x, y, z = pose
    if not all(map(isfinite, pose)):
        return pose
    sample_x, sample_y, dx, dy = _REACH_SAMPLES.T
    expected_x = np.interp(y, sample_y, sample_x)
    outside_y = max(sample_y[0] - y, y - sample_y[-1], 0.0)
    distance = max(abs(x - expected_x), outside_y)
    weight = np.interp(distance, (0.01, 0.03), (1.0, 0.0))
    return (float(x + weight * np.interp(y, sample_y, dx)),
            float(y + weight * np.interp(y, sample_y, dy)), z)


class StationaryGrasp(Node):
    def __init__(self):
        super().__init__('stationary_grasp')
        hover_only = self.declare_parameter('hover_only', False).value
        self._compensate_reach = self.declare_parameter('compensate_reach', False).value
        self._hover_only = hover_only or self._compensate_reach
        mission = load_config('mission.yaml')['mission_orchestrator']['ros__parameters']
        locate_config = dict(mission.get('cube_locate_opencv', {}))
        locate_config['cmd_vel_topic'] = None
        self.ctx = MissionContext(
            arm=ArmSkill(self),
            cube_locate=CubeLocateSkill(
                self, service=mission.get('cube_locate_service', '/cube_detector/detect'),
                backend='yolo', **locate_config),
            cube_classify=CubeClassifySkill(
                self, service=mission.get('cube_classify_service', '/cube_detector/detect'),
                labels_file=mission.get('cube_labels_file', 'cube_labels.yaml'), simulate=False),
        )
        self._detector = self.ctx.cube_locate._ensure_client()
        self._grasp_started = False
        offset = float(mission.get('grasp_y_offset_m', 0.0))
        states = MissionStates(self, grasp_y_offset_m=offset)
        self.sm = StateMachine(log=self.get_logger().info)
        self.sm.set_abort_target(Phase.FAILED)

        def spec(phase):
            return StateSpec.from_dict(mission.get('states', {}).get(phase.name, {}))

        def reset_classify(ctx):
            ctx.reset_current_cube()
            ctx.cube_classify.reset_sampling()

        def classify_cube(ctx):
            outcome = states.handle_classify_cube(ctx)
            if outcome == OUT_SUCCEEDED and self._compensate_reach:
                pose = ctx.cube_grasp_pose
                if pose is not None:
                    corrected = _compensated_hover_pose(pose)
                    ctx.cube_grasp_pose = corrected
                    dx_mm = (corrected[0] - pose[0]) * 1000
                    dy_mm = (corrected[1] - pose[1]) * 1000
                    self.get_logger().info(
                        f'[HOVER] 前伸补偿 X={dx_mm:+.1f} mm Y={dy_mm:+.1f} mm')
            return outcome

        def release_cube(ctx):
            outcome = states._arm_pose(ctx, 'drop', feedback_first=True)
            if outcome != OUT_SUCCEEDED:
                return outcome
            ctx.arm._servo_pwm([(_JOINT_MAP['r_joint'], _GRIP_OPEN_PWM)], duration=1.0)
            if not ctx.arm.wait_release_done():
                ctx.last_error = 'RELEASE_CUBE: gripper opening unconfirmed'
                return OUT_ABORTED
            outcome = states._arm_pose(ctx, 'box_2_raise', feedback_first=True)
            if outcome != OUT_SUCCEEDED:
                return outcome
            return states._arm_pose(ctx, 'navigation', feedback_first=True)

        self.sm.register(Phase.OBSERVE, lambda ctx: states._arm_pose(ctx, 'located_item'),
                         StateSpec(), {OUT_SUCCEEDED: Phase.LOCATE_CUBE})
        self.sm.register(Phase.LOCATE_CUBE, states.handle_locate_cube, spec(Phase.LOCATE_CUBE),
                         {OUT_SUCCEEDED: Phase.CLASSIFY_CUBE}, on_enter=states.reset_locate)
        self.sm.register(Phase.CLASSIFY_CUBE, classify_cube, spec(Phase.CLASSIFY_CUBE),
                         {OUT_SUCCEEDED: Phase.GRASP_CUBE, OUT_REDO: Phase.LOCATE_CUBE},
                         on_enter=reset_classify)
        after_grasp = Phase.DONE if self._hover_only else Phase.LIFT_CUBE
        self.sm.register(Phase.GRASP_CUBE,
                         lambda ctx: states.handle_grasp_cube(ctx, hover_only=self._hover_only),
                         spec(Phase.GRASP_CUBE),
                         {OUT_SUCCEEDED: after_grasp, OUT_REDO: Phase.LOCATE_CUBE})
        self.sm.register(Phase.LIFT_CUBE, states.handle_lift_cube, spec(Phase.LIFT_CUBE),
                         {OUT_SUCCEEDED: Phase.RELEASE_CUBE, OUT_REDO: Phase.LOCATE_CUBE})
        self.sm.register(Phase.RELEASE_CUBE, release_cube, StateSpec(),
                         {OUT_SUCCEEDED: Phase.DONE})
        self.sm.enter(Phase.IDLE, self.ctx)
        self.create_service(Trigger, '~/start', self._start)
        self.create_service(Trigger, '~/stop', self._stop)
        mode = '悬停测量' if self._hover_only else '原地抓取'
        self.get_logger().info(f'{mode}待命，Y 补偿 {offset * 1000:+.1f} mm，'
                               f'调用 {self.get_name()}/start 后开始')
        if self._compensate_reach:
            self.get_logger().info('已启用三点前伸补偿')

    @property
    def mission_interrupted(self):
        return self.sm.state is Phase.STOPPED or not rclpy.ok(context=self.context)

    def _start(self, _request, response):
        retry_safe = self.sm.state is Phase.FAILED and not self._grasp_started
        if self.sm.state not in (Phase.IDLE, Phase.DONE) and not retry_safe:
            response.message = f'当前状态 {self.sm.state.name}，无法开始新一轮'
        elif not self._detector.service_is_ready() or not self.count_subscribers('/servo_controller'):
            response.message = 'YOLO 或舵机控制器尚未就绪，等启动完成后重试'
        else:
            self.ctx.reset_mission()
            self._grasp_started = False
            self.ctx._classify_redos = 0
            self.ctx._grasp_approach_retried = False
            self.sm.enter(Phase.OBSERVE, self.ctx)
            response.success = True
            response.message = ('开始原地找物并悬停' if self._hover_only
                                else '开始原地找物、抓取、松爪和收臂')
        return response

    def _stop(self, _request, response):
        if self.sm.state not in (Phase.IDLE, *_TERMINAL):
            self.sm.enter(Phase.STOPPED, self.ctx)
        response.success = True
        response.message = '后续动作已停止，夹爪保持当前状态'
        return response

    def tick(self):
        if self.sm.state is Phase.GRASP_CUBE:
            self._grasp_started = True
        try:
            self.sm.tick(self.ctx)
        except MissionStopped:
            return
        except Exception as exc:
            self.ctx.last_error = f'{self.sm.state.name}: {exc}'
            self.sm.enter(Phase.FAILED, self.ctx)
        if self.sm.state is Phase.FAILED:
            self.get_logger().error(self.ctx.last_error or '原地抓取失败')
        elif self.sm.state is Phase.DONE:
            if self._hover_only:
                self.get_logger().info('悬停测量就绪，夹爪保持张开，可再次调用 /stationary_grasp/start')
            else:
                self.get_logger().info('抓取测试完成，已松爪收臂，可再次调用 /stationary_grasp/start')


def main(args=None):
    rclpy.init(args=args)
    node = StationaryGrasp()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        while rclpy.ok():
            executor.spin_once(timeout_sec=0.05)
            if node.sm.state not in (Phase.IDLE, *_TERMINAL):
                node.tick()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
