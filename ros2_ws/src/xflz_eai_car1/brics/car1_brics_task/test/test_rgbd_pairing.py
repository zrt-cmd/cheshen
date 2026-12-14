import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import rclpy
from sensor_msgs.msg import Image
from std_srvs.srv import Trigger

from car1_brics_task.skills.cube_skill import CubeTopSampler, OpenCVColorLocator
from car1_brics_task.stationary_grasp import Phase, StationaryGrasp


class FramePairTest(unittest.TestCase):
    def setUp(self):
        self.node = Mock()
        self.clock = self.node.get_clock().now
        self.clock.return_value.nanoseconds = 1_000_000_000
        self.loc = OpenCVColorLocator(self.node, use_tf=False)
        self.sampler = CubeTopSampler(self.loc)
        self.clock.return_value.nanoseconds = 1_480_000_000

    @staticmethod
    def image(ms, width=640):
        msg = Image(width=width, height=480)
        msg.header.stamp.sec = ms // 1000
        msg.header.stamp.nanosec = ms % 1000 * 1_000_000
        return msg

    def test_uses_matching_old_depth_when_latest_depth_is_too_new(self):
        rgb = self.image(1250)
        matching = self.image(1250)
        self.loc._on_rgb(rgb)
        self.loc._on_depth(matching)
        self.loc._on_depth(self.image(1450))
        self.assertEqual(self.sampler._select_frame_pair(1_480_000_000), (rgb, matching))

    def test_uses_nearest_distinct_pair_and_rejects_reused_depth(self):
        a, b, c = self.image(1360), self.image(1410), self.image(1420)
        self.loc._on_rgb(a)
        self.loc._on_rgb(b)
        self.loc._on_depth(c)
        self.assertEqual(self.sampler._select_frame_pair(1_480_000_000), (b, c))
        self.sampler._last_depth_stamp = 1_420_000_000
        self.loc._on_rgb(self.image(1480))
        self.assertIsNone(self.sampler._select_frame_pair(1_480_000_000))

    def test_rejects_future_stale_wrong_size_or_excess_skew(self):
        self.loc._on_rgb(self.image(1120))
        self.loc._on_depth(self.image(1250))
        self.loc._on_depth(self.image(1120, width=320))
        self.loc._on_depth(self.image(1700))
        self.assertIsNone(self.sampler._select_frame_pair(1_480_000_000))
        self.loc._on_depth(self.image(1130))
        self.assertIsNone(self.sampler._select_frame_pair(1_700_000_000))

    def test_ros_request_uses_paired_rgb_and_projection_uses_depth_time(self):
        rgb, depth = self.image(1350), self.image(1390)
        self.loc._on_rgb(rgb)
        self.loc._on_depth(depth)
        self.loc._on_depth(self.image(1470))
        self.loc._tf_buffer = Mock()
        transform = self.loc._tf_buffer.lookup_transform.return_value
        self.loc._frames = Mock(return_value=(None, object()))
        client = Mock()
        candidate = SimpleNamespace(confidence=.92, class_id=0)
        future = client.call_async.return_value
        future.result.return_value = SimpleNamespace(success=True, detections=[candidate])
        self.sampler._select = Mock(return_value=None)
        self.sampler.tick(client, require_class=True)
        self.assertIs(client.call_async.call_args.args[0].image, rgb)
        self.sampler.tick(client, require_class=True)
        self.assertEqual(self.loc._tf_buffer.lookup_transform.call_args.args[2].nanoseconds,
                         1_390_000_000)
        self.assertIs(self.sampler._select.call_args.args[-1], transform)

    def test_classification_times_out_and_can_reacquire(self):
        client = Mock()
        client.service_is_ready.return_value = False
        with patch('car1_brics_task.skills.cube_skill.time.monotonic') as monotonic:
            monotonic.return_value = 10
            self.assertEqual(self.sampler.tick(client, require_class=True).message, 'running')
            monotonic.return_value = 10 + CubeTopSampler.CLASSIFY_LIMIT_S
            result = self.sampler.tick(client, require_class=True)
        self.assertFalse(result.success)
        self.assertIn('timed out', result.message)


class StationaryPregraspRetryTest(unittest.TestCase):
    def test_retry_is_available_only_before_grasp_started(self):
        rclpy.init()
        self.addCleanup(rclpy.try_shutdown)
        node = StationaryGrasp()
        self.addCleanup(node.destroy_node)
        node._detector = Mock()
        node.count_subscribers = Mock(return_value=1)
        node.sm.enter(Phase.FAILED, node.ctx)
        self.assertTrue(node._start(None, Trigger.Response()).success)
        self.assertIs(node.sm.state, Phase.OBSERVE)

        node._grasp_started = True
        node.sm.enter(Phase.FAILED, node.ctx)
        self.assertFalse(node._start(None, Trigger.Response()).success)
