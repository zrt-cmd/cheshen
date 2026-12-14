import math
import time
import unittest
from unittest.mock import Mock

from car1_brics_task.skills.arm_skill import ArmSkill


class GraspWristSequenceTest(unittest.TestCase):
    def setUp(self):
        self.arm = ArmSkill(Mock())
        self.actions = Mock()
        self.arm._servo_pwm = self.actions.send
        self.arm._wait_joint_pwm = self.actions.confirm
        self.actions.confirm.return_value = True
        self.arm._wait_gripper_open = Mock(return_value=True)
        self.arm._wait_gripper_closed = Mock(return_value={'r_joint': 1300})
        self.arm._pump_servo_feedback = Mock()

    def grasp(self, wrist_yaw):
        return self.arm.ik_grasp(0.2855, 0.0796, 0.0210, pitch=math.pi,
                                 wrist_yaw=wrist_yaw)

    def test_wrist_moves_with_base_and_is_confirmed_before_arm_motion(self):
        self.assertTrue(self.grasp(0.0).success)

        events = self.actions.mock_calls
        self.assertEqual([event[0] for event in events[:4]],
                         ['send', 'confirm', 'confirm', 'send'])
        self.assertEqual({axis for axis, _ in events[0].args[0]}, {0, 4, 5})
        self.assertEqual([axis for axis, _ in events[1].args[0]], [0])
        self.assertEqual([axis for axis, _ in events[2].args[0]], [4])
        later_moves = self.actions.send.call_args_list[1:]
        self.assertEqual([{axis for axis, _ in move.args[0]} for move in later_moves],
                         [{1, 2, 3}, {1, 2, 3}, {5}, {5}])
        after_approach, after_descent = self.actions.confirm.call_args_list[2:]
        self.assertEqual({axis for axis, _ in after_approach.args[0]}, {1, 2, 3, 4})
        self.assertEqual({axis for axis, _ in after_descent.args[0]}, {1, 2, 3, 4})

    def base_goal(self):
        initial_batch = self.actions.send.call_args_list[0].args[0]
        return dict(initial_batch)[0]

    def set_hover_base_readback(self, error):
        self.arm._servo_received_at = time.monotonic()
        self.arm._read_actual_pulses = Mock(
            side_effect=lambda: {'arm_joint1': self.base_goal() + error})

    def test_reports_individual_joint_feedback_at_hover_and_descent(self):
        del self.arm._wait_joint_pwm
        samples = []

        def settled(joints, targets):
            read = {joint: goal + (-3 if i % 2 else 4)
                    for i, (joint, goal) in enumerate(targets.items())}
            if len(joints) == 4:
                samples.append((targets, read))
            return read

        self.arm._wait_pulses_settled = Mock(side_effect=settled)
        self.assertTrue(self.grasp(0.0).success)
        messages = [call.args[0] for call in self.arm._node.get_logger().info.call_args_list]
        reports = [message for message in messages if '关节回读（到位）' in message]
        self.assertEqual(len(reports), 2)
        for label, report, (targets, read) in zip(('方块上方', '臂体'), reports, samples):
            self.assertIn(label, report)
            for joint in ('arm_joint2', 'arm_joint3', 'arm_joint4', 'arm_joint5'):
                goal, actual = targets[joint], read[joint]
                self.assertIn(f'{joint} 目标 {goal} 回读 {actual} 差 {actual - goal:+d}', report)

    def test_logs_base_readback_at_hover(self):
        self.set_hover_base_readback(-1)
        self.assertTrue(self.grasp(0.0).success)
        messages = [call.args[0] for call in self.arm._node.get_logger().info.call_args_list]
        reports = [message for message in messages if '悬停底座 arm_joint1' in message]
        self.assertEqual(len(reports), 1)
        self.assertIn(f'回读 {self.base_goal() - 1}', reports[0])
        self.assertLess(messages.index(reports[0]),
                        next(i for i, message in enumerate(messages) if '臂体到 IK 位' in message))

    def test_base_trims_in_either_direction_at_hover(self):
        for error in (-3, 3):
            with self.subTest(error=error):
                self.setUp()
                self.set_hover_base_readback(error)
                self.arm._wait_pulses_settled = Mock(
                    side_effect=lambda joints, **kwargs: {'arm_joint1': self.base_goal()})
                self.assertTrue(self.grasp(0.0).success)
                self.assertEqual(self.actions.send.call_args_list[2].args[0],
                                 [(0, self.base_goal() - error)])
                self.arm._wait_pulses_settled.assert_called_once_with(
                    ['arm_joint1'], targets={'arm_joint1': self.base_goal()}, target_tolerance=2)

    def test_base_is_not_trimmed_inside_two_ticks(self):
        self.set_hover_base_readback(2)
        self.assertTrue(self.grasp(0.0).success)
        self.assertEqual({axis for axis, _ in self.actions.send.call_args_list[2].args[0]},
                         {1, 2, 3})

    def test_unconfirmed_base_trim_stops_before_descent(self):
        self.set_hover_base_readback(-3)
        self.arm._wait_pulses_settled = Mock(return_value=None)
        result = self.grasp(0.0)
        self.assertFalse(result.success)
        self.assertEqual(result.message, 'arm approach position unconfirmed')
        self.assertEqual(self.actions.send.call_count, 3)

    def test_arm_stays_at_observation_if_wrist_alignment_is_unconfirmed(self):
        self.actions.confirm.side_effect = (
            lambda joints, label, duration: not (len(joints) == 1 and joints[0][0] == 4)
        )
        result = self.grasp(0.0)
        self.assertFalse(result.success)
        self.assertEqual(result.message, 'arm approach position unconfirmed')
        self.assertEqual(self.actions.send.call_count, 1)

    def test_grasp_without_edge_angle_keeps_original_joint_batches(self):
        self.assertTrue(self.grasp(None).success)
        issued = self.actions.send.call_args_list
        self.assertEqual([{axis for axis, _ in move.args[0]} for move in issued],
                         [{0, 5}, {1, 2, 3, 4}, {5}, {5}])

    def test_hover_mode_stops_after_open_and_approach(self):
        self.set_hover_base_readback(2)
        result = self.arm.ik_grasp(0.2855, 0.0796, 0.0210, pitch=math.pi,
                                   wrist_yaw=0.0, hover_only=True)

        self.assertTrue(result.success, result.message)
        commands = [dict(call.args[0]) for call in self.actions.send.call_args_list]
        self.assertEqual([set(command) for command in commands], [{0, 4, 5}, {1, 2, 3}])
        self.assertEqual(commands[0][5], 1000.0)
        self.arm._wait_gripper_closed.assert_not_called()

    def test_hover_requires_an_edge_before_issuing_motion(self):
        result = self.arm.ik_grasp(0.2855, 0.0796, 0.0210, pitch=math.pi,
                                   hover_only=True)

        self.assertFalse(result.success)
        self.actions.send.assert_not_called()
