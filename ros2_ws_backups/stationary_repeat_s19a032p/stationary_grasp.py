"""Run the original pickup arm stages while keeping the chassis stationary."""

from enum import Enum, auto

import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from std_srvs.srv import Trigger

from .mission_context import MissionContext
from .skills.arm_skill import ArmSkill
from .skills.base_skill import MissionStopped
from .skills.cube_skill import CubeClassifySkill, CubeLocateSkill
from .state_machine import OUT_REDO, OUT_SUCCEEDED, StateMachine, StateSpec
from .states.mission_states import MissionStates
from .utils.yaml_loader import load_config


class Phase(Enum):
    IDLE = auto()
    OBSERVE = auto()
    LOCATE_CUBE = auto()
    CLASSIFY_CUBE = auto()
    GRASP_CUBE = auto()
    LIFT_CUBE = auto()
    DONE = auto()
    FAILED = auto()
    STOPPED = auto()


_TERMINAL = (Phase.DONE, Phase.FAILED, Phase.STOPPED)


class StationaryGrasp(Node):
    def __init__(self):
        super().__init__('stationary_grasp')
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
        offset = float(mission.get('grasp_y_offset_m', 0.0))
        states = MissionStates(self, grasp_y_offset_m=offset)
        self.sm = StateMachine(log=self.get_logger().info)
        self.sm.set_abort_target(Phase.FAILED)

        def spec(phase):
            return StateSpec.from_dict(mission.get('states', {}).get(phase.name, {}))

        def reset_classify(ctx):
            ctx.reset_current_cube()
            ctx.cube_classify.reset_sampling()

        self.sm.register(Phase.OBSERVE, lambda ctx: states._arm_pose(ctx, 'located_item'),
                         StateSpec(), {OUT_SUCCEEDED: Phase.LOCATE_CUBE})
        self.sm.register(Phase.LOCATE_CUBE, states.handle_locate_cube, spec(Phase.LOCATE_CUBE),
                         {OUT_SUCCEEDED: Phase.CLASSIFY_CUBE}, on_enter=states.reset_locate)
        self.sm.register(Phase.CLASSIFY_CUBE, states.handle_classify_cube, spec(Phase.CLASSIFY_CUBE),
                         {OUT_SUCCEEDED: Phase.GRASP_CUBE, OUT_REDO: Phase.LOCATE_CUBE},
                         on_enter=reset_classify)
        self.sm.register(Phase.GRASP_CUBE, states.handle_grasp_cube, spec(Phase.GRASP_CUBE),
                         {OUT_SUCCEEDED: Phase.LIFT_CUBE, OUT_REDO: Phase.LOCATE_CUBE})
        self.sm.register(Phase.LIFT_CUBE, states.handle_lift_cube, spec(Phase.LIFT_CUBE),
                         {OUT_SUCCEEDED: Phase.DONE, OUT_REDO: Phase.LOCATE_CUBE})
        self.sm.enter(Phase.IDLE, self.ctx)
        self.create_service(Trigger, '~/start', self._start)
        self.create_service(Trigger, '~/stop', self._stop)
        self.get_logger().info(f'原地抓取待命，Y 补偿 {offset * 1000:+.1f} mm，'
                               f'调用 {self.get_name()}/start 后开始')

    @property
    def mission_interrupted(self):
        return self.sm.state is Phase.STOPPED or not rclpy.ok(context=self.context)

    def _start(self, _request, response):
        if self.sm.state is not Phase.IDLE:
            response.message = '每次启动执行一轮原地抓取，当前已触发'
        elif not self._detector.service_is_ready() or not self.count_subscribers('/servo_controller'):
            response.message = 'YOLO 或舵机控制器尚未就绪，等启动完成后重试'
        else:
            self.sm.enter(Phase.OBSERVE, self.ctx)
            response.success = True
            response.message = '开始原地找物、抓取和收臂'
        return response

    def _stop(self, _request, response):
        if self.sm.state not in (Phase.IDLE, *_TERMINAL):
            self.sm.enter(Phase.STOPPED, self.ctx)
        response.success = True
        response.message = '后续动作已停止，夹爪保持当前状态'
        return response

    def tick(self):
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
            self.get_logger().info('收臂完成，夹爪保持夹持')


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
