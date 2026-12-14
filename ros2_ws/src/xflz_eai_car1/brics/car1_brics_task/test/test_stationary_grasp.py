import importlib.util
import unittest
from types import SimpleNamespace
from unittest.mock import Mock

import rclpy
from geometry_msgs.msg import Twist
from std_srvs.srv import Trigger

from car1_brics_task.skills.base_skill import SkillResult
from car1_brics_task.skills.cube_skill import CubeLocateSkill
from car1_brics_task.utils.yaml_loader import load_config


class StationaryGraspTest(unittest.TestCase):
    def test_disabled_motion_never_plans_or_publishes_a_drive_command(self):
        node = Mock()
        locate = CubeLocateSkill(node, cmd_vel_topic=None)
        target = {'forward': 0.50, 'lateral': 0.0, 'height': 0.05}
        self.assertEqual(locate.plan_step(target)['mode'], 'done')

        cmd = Twist()
        cmd.linear.x = 0.1
        locate.publish_cmd(cmd)
        locate.publish_cmd(locate.stop_cmd())
        node.create_publisher.assert_not_called()

    def test_default_locate_still_plans_forward_motion(self):
        locate = CubeLocateSkill(Mock())
        plan = locate.plan_step({'forward': 0.50, 'lateral': 0.0, 'height': 0.05})
        self.assertEqual(plan['mode'], 'lin')
        self.assertGreater(plan['cmd'].linear.x, 0.0)

    def test_releases_after_lift_and_restarts_via_service_without_old_retry_state(self):
        self.assertIsNotNone(
            importlib.util.find_spec('car1_brics_task.stationary_grasp'),
            'the standalone stationary grasp entry point is missing',
        )
        from car1_brics_task.stationary_grasp import Phase, StationaryGrasp

        rclpy.init()
        self.addCleanup(rclpy.try_shutdown)
        node = StationaryGrasp()
        self.addCleanup(node.destroy_node)
        ctx = node.ctx
        target = (0.285, 0.015, 0.05)
        arm = ctx.arm = Mock()
        arm.set_pose.return_value = SkillResult.ok()
        arm.wait_pose_done.return_value = True
        arm.grasp_pitch.return_value = 3.14
        arm.ik_grasp.return_value = SkillResult.ok({'gripped': True})
        arm.wait_grasp_retained.return_value = True
        ctx.cube_locate.detect = Mock(return_value=SkillResult.ok(dict(
            zip(('forward', 'lateral', 'height'), target))))
        ctx.cube_classify = SimpleNamespace(reset_sampling=lambda: None,
            classify_continuous_tick=lambda _: ('ok', {
                'angle': 0.2, 'pose': target, 'frames': 3, 'bbox': [10, 20, 50, 60],
            }))

        node._detector = Mock()
        node._detector.service_is_ready.return_value = True
        node.count_subscribers = Mock(return_value=1)
        arm.wait_release_done.return_value = True
        mission = load_config('mission.yaml')['mission_orchestrator']['ros__parameters']

        for cycle in (1, 2):
            self.assertTrue(node._start(None, Trigger.Response()).success)
            self.assertEqual(getattr(ctx, '_grasp_empty_retries', 0), 0)
            self.assertFalse(getattr(ctx, '_grasp_approach_retried', False))
            self.assertEqual(getattr(ctx, '_classify_redos', 0), 0)
            self.assertFalse(node._start(None, Trigger.Response()).success)
            node.sm.tick(ctx)
            self.assertIs(node.sm.state, Phase.LOCATE_CUBE)
            node.sm.tick(ctx)
            self.assertIs(node.sm.state, Phase.CLASSIFY_CUBE)
            ctx._locate_settle_until = 0.0
            node.sm.tick(ctx)
            self.assertIs(node.sm.state, Phase.GRASP_CUBE)
            node.sm.tick(ctx)
            self.assertIs(node.sm.state, Phase.LIFT_CUBE)
            node.sm.tick(ctx)
            self.assertEqual(node.sm.state.name, 'RELEASE_CUBE')
            self.assertEqual(arm.wait_release_done.call_count, cycle - 1)
            self.assertFalse(node._start(None, Trigger.Response()).success)
            node.sm.tick(ctx)
            self.assertIs(node.sm.state, Phase.DONE)
            self.assertEqual(arm.wait_release_done.call_count, cycle)
            self.assertEqual(arm._servo_pwm.call_args.args[0], [(5, 1000.0)])
            self.assertEqual([call.args[0] for call in arm.set_pose.call_args_list[-3:]],
                             ['drop', 'box_2_raise', 'navigation'])
            args, kwargs = arm.ik_grasp.call_args
            self.assertAlmostEqual(args[1], target[1] + mission.get('grasp_y_offset_m', 0.0))
            self.assertAlmostEqual(kwargs['wrist_yaw'], 0.2)
            self.assertEqual(arm.wait_grasp_retained.call_count, 2 * cycle)
            ctx._grasp_empty_retries = 2
            ctx._grasp_approach_retried = True
            ctx._classify_redos = 1
            node.sm.tick(ctx)
            self.assertIs(node.sm.state, Phase.DONE)
            self.assertEqual(arm.ik_grasp.call_count, cycle)

        self.assertIsNone(ctx.nav)
        self.assertIsNone(ctx.tts)
        self.assertIsNone(ctx.cube_locate._cmd_pub)

    def test_detected_cube_reaches_hover_and_keeps_pose_until_next_start(self):
        from car1_brics_task.stationary_grasp import Phase, StationaryGrasp

        rclpy.init(args=['--ros-args', '-p', 'hover_only:=true'])
        self.addCleanup(rclpy.try_shutdown)
        node = StationaryGrasp()
        self.addCleanup(node.destroy_node)
        ctx = node.ctx
        target = (0.285, 0.015, 0.05)
        arm = ctx.arm = Mock()
        arm.set_pose.return_value = SkillResult.ok()
        arm.wait_pose_done.return_value = True
        arm.grasp_pitch.return_value = 3.14
        arm.ik_grasp.return_value = SkillResult.ok()
        ctx.cube_locate.detect = Mock(return_value=SkillResult.ok(dict(
            zip(('forward', 'lateral', 'height'), target))))
        ctx.cube_classify = SimpleNamespace(
            reset_sampling=lambda: None, classify_continuous_tick=lambda _: ('ok', {
                'angle': 0.2, 'pose': target, 'frames': 3, 'bbox': [10, 20, 50, 60],
            }))
        node._detector = Mock()
        node._detector.service_is_ready.return_value = True
        node.count_subscribers = Mock(return_value=1)

        self.assertTrue(node._start(None, Trigger.Response()).success)
        node.tick()
        node.tick()
        self.assertIs(node.sm.state, Phase.CLASSIFY_CUBE)
        ctx._locate_settle_until = 0.0
        node.tick()
        self.assertIs(node.sm.state, Phase.GRASP_CUBE)
        node.tick()
        self.assertIs(node.sm.state, Phase.DONE)
        node.tick()
        self.assertIs(node.sm.state, Phase.DONE)

        args, kwargs = arm.ik_grasp.call_args
        self.assertAlmostEqual(args[0], target[0])
        self.assertAlmostEqual(kwargs['wrist_yaw'], 0.2)
        self.assertTrue(kwargs['hover_only'])
        self.assertEqual([call.args[0] for call in arm.set_pose.call_args_list],
                         ['located_item'])
        arm.wait_grasp_retained.assert_not_called()
        arm.wait_release_done.assert_not_called()
        arm._servo_pwm.assert_not_called()
        self.assertIsNone(ctx.cube_locate._cmd_pub)
        self.assertTrue(node._start(None, Trigger.Response()).success)
        self.assertIs(node.sm.state, Phase.OBSERVE)

    def test_configured_grasp_moves_left_and_right_by_requested_offsets(self):
        from car1_brics_task.state_machine import OUT_SUCCEEDED
        from car1_brics_task.states.mission_states import MissionStates

        mission = load_config('mission.yaml')['mission_orchestrator']['ros__parameters']
        names = ('grasp_y_offset_m', 'grasp_left_y_offset_m', 'grasp_right_y_offset_m')
        config = {name: mission[name] for name in names}
        center, left, right = (config[name] for name in names)
        states = MissionStates(Mock(), **config)
        offsets = [
            (0.050, left), (-0.060, right), (0.0, center), (-0.012, center),
            (0.0225, (center + left) / 2), (-0.0225, (center + right) / 2),
        ]
        for hover_only in (False, True):
            for lateral, offset in offsets:
                with self.subTest(hover_only=hover_only, lateral=lateral):
                    arm = Mock()
                    arm.ik_grasp.return_value = SkillResult.ok({'gripped': True})
                    ctx = SimpleNamespace(arm=arm, dry_run=False, cube_idx=0,
                                          cube_grasp_pose=(0.32, lateral, 0.04),
                                          cube_yaw=0.2)
                    outcome = states.handle_grasp_cube(ctx, hover_only=hover_only)
                    self.assertEqual(outcome, OUT_SUCCEEDED)
                    arm.ik_grasp.assert_called_once()
                    self.assertAlmostEqual(arm.ik_grasp.call_args.args[0], 0.32)
                    self.assertAlmostEqual(arm.ik_grasp.call_args.args[1], lateral + offset)
