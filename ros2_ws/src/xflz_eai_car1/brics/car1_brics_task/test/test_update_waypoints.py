import importlib
import importlib.util
import math
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase

import yaml


class WaypointEditorTest(TestCase):
    def setUp(self):
        self.assertIsNotNone(importlib.util.find_spec('car1_brics_task.update_waypoints'),
                             'numbered waypoint editor is missing')
        self.editor = importlib.import_module('car1_brics_task.update_waypoints')
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.backups = self.root / 'ros2_backups' / 'mission_waypoints'
        self.source = self.root / 'waypoints.yaml'
        self.source.write_text(
            '# Field notes\nwaypoints:\n  pickup_1:\n    x: 0.52 # first point\n'
            '    y: -0.42\n    yaw: -0.03\n    description: pickup\n'
            '  parking:\n    x: 0.07\n    y: -0.04\n    yaw: -3.114\n'
            '    description: return only\n',
            encoding='utf-8',
        )
        with self.source.open('a', encoding='utf-8') as file:
            for name, _ in self.editor.WAYPOINTS.values():
                if name not in ('pickup_1', 'parking'):
                    file.write(f'  {name}:\n    x: 1.0\n    y: 0.0\n    yaw: 0.0\n')
        self.link = self.root / 'installed.yaml'
        self.link.symlink_to(self.source)

    def test_number_mapping_uses_the_mission_waypoint_keys(self):
        self.assertEqual({number: name for number, (name, _) in self.editor.WAYPOINTS.items()},
                         dict(enumerate(('pickup_1', 'pickup_2', 'pickup_3', 'warehouse_scan',
                                         'warehouse_A', 'warehouse_B', 'warehouse_C', 'parking'), 1)))

    def test_save_updates_pose_in_source_through_symlink(self):
        original = self.source.read_text(encoding='utf-8')
        self.editor.update_waypoint(self.link, 'parking', (0.1234567, -0.2, math.pi),
                                    self.backups)

        self.assertTrue(self.link.is_symlink())
        data = yaml.safe_load(self.link.read_text(encoding='utf-8'))['waypoints']
        self.assertEqual(data['parking'],
                         {'x': 0.123457, 'y': -0.2, 'yaw': 3.141593, 'description': 'return only'})
        self.assertEqual(data['pickup_1'], yaml.safe_load(original)['waypoints']['pickup_1'])
        self.assertIn('    x: 0.52 # first point', self.source.read_text(encoding='utf-8'))
        self.assertEqual(list(self.backups.glob('*.yaml')), [])

    def test_missing_waypoint_or_invalid_pose_does_not_change_config(self):
        original = self.link.read_bytes()
        with self.assertRaises(ValueError):
            self.editor.update_waypoint(self.link, 'warehouse_D', (1.0, 2.0, 0.0), self.backups)
        with self.assertRaises(ValueError):
            self.editor.update_waypoint(self.link, 'parking', (math.nan, 2.0, 0.0), self.backups)
        self.assertEqual(self.link.read_bytes(), original)

    def test_capture_uses_transform_published_after_number_was_entered(self):
        from unittest.mock import Mock, patch

        from geometry_msgs.msg import TransformStamped
        from rclpy.clock import ClockType
        from rclpy.time import Time

        node = Mock()
        clock = node.get_clock.return_value
        clock.now.side_effect = [Time(seconds=10.0, clock_type=ClockType.ROS_TIME),
                                 Time(seconds=10.2, clock_type=ClockType.ROS_TIME),
                                 Time(seconds=10.2, clock_type=ClockType.ROS_TIME)]
        before = TransformStamped()
        before.header.stamp = Time(seconds=9.9).to_msg()
        before.transform.rotation.w = 1.0
        before.transform.translation.x = 0.3
        after = TransformStamped()
        after.header.stamp = Time(seconds=10.1).to_msg()
        after.transform.translation.x = 0.6
        after.transform.translation.y = -0.4
        after.transform.rotation.z = math.sin(math.pi / 4)
        after.transform.rotation.w = math.cos(math.pi / 4)
        buffer = Mock()
        buffer.lookup_transform.side_effect = [before, after]

        with patch.object(self.editor.rclpy, 'ok', return_value=True), \
                patch.object(self.editor.rclpy, 'spin_once'):
            x, y, yaw = self.editor._read_pose(node, buffer)
        self.assertEqual((x, y), (0.6, -0.4))
        self.assertAlmostEqual(yaw, math.pi / 2)

    def _run_editor(self, args, commands, poses):
        import sys
        from unittest.mock import patch

        with patch.object(sys, 'argv', ['update_waypoints', *args]), \
                patch.object(self.editor.Path, 'home', return_value=self.root), \
                patch.object(self.editor, 'config_path', return_value=self.link), \
                patch.object(self.editor, '_read_pose', side_effect=poses), \
                patch('builtins.input', side_effect=commands), \
                patch('builtins.print'):
            self.assertEqual(self.editor.main(), 0)

    def test_start_then_quit_creates_one_backup_of_the_original_config(self):
        original = self.source.read_bytes()
        self._run_editor([], ['q'], [])
        backups = list(self.backups.glob('*.yaml'))
        self.assertEqual(len(backups), 1)
        self.assertEqual(backups[0].read_bytes(), original)
        self.assertEqual(self.source.read_bytes(), original)

    def test_multiple_saves_use_the_startup_backup(self):
        original = self.source.read_bytes()
        self._run_editor([], ['1', '8', 'q'], [(0.3, -0.4, 0.5), (0.1, -0.2, -3.0)])
        backups = list(self.backups.glob('*.yaml'))
        self.assertEqual(len(backups), 1)
        self.assertEqual(backups[0].read_bytes(), original)
        values = yaml.safe_load(self.source.read_bytes())['waypoints']
        self.assertEqual((values['pickup_1']['x'], values['pickup_1']['yaw']), (0.3, 0.5))
        self.assertEqual((values['parking']['x'], values['parking']['yaw']), (0.1, -3.0))

    def test_list_only_keeps_the_backup_folder_untouched(self):
        self._run_editor(['--list'], [], [])
        self.assertFalse(self.backups.exists())
