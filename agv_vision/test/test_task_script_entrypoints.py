"""直接启动单工位脚本时，应优先使用脚本所在的源码包。"""

import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock, patch

import numpy as np


TASKS = Path(__file__).resolve().parents[1] / 'agv_vision' / 'tasks'
sys.path.insert(0, str(TASKS.parents[1]))

from agv_vision.serial_protocol import STM32Protocol
from agv_vision.tasks import ring_place, ring_place_grab, stack_place, turntable_grab


class TaskScriptEntrypointTests(unittest.TestCase):
    def test_direct_scripts_work_with_an_older_package_on_pythonpath(self):
        with TemporaryDirectory() as temp:
            old_package = Path(temp) / 'agv_vision'
            old_package.mkdir()
            (old_package / '__init__.py').touch()
            env = os.environ.copy()
            env['PYTHONPATH'] = os.pathsep.join(filter(None, (temp, env.get('PYTHONPATH'))))
            for script in ('turntable_grab.py', 'ring_place_grab.py', 'ring_place.py', 'stack_place.py'):
                with self.subTest(script=script):
                    result = subprocess.run(
                        [sys.executable, script, '--help'], cwd=TASKS, env=env,
                        capture_output=True, text=True, timeout=15,
                    )
                    self.assertEqual(result.returncode, 0, result.stderr)
                    self.assertIn('usage:', result.stdout)

    def test_camera_manual_keys_advance_all_tasks_without_a_serial_connection(self):
        frame = np.zeros((480, 640, 3), dtype=np.uint8)
        no_material = Mock(detect_all=Mock(return_value=[]))
        for task, factory, extra, steps, count_field in (
                (turntable_grab, turntable_grab.MergeTurntableLoop, ['--seq', '234+123'], 3, 'done_count'),
                (ring_place, ring_place.RingPlaceTest, [], 3, 'place_count'),
                (ring_place_grab, ring_place_grab.RingPlaceGrabTest,
                 ['--ring-id-mode', 'tracking', '--headless'], 6, 'grab_count')):
            with self.subTest(task=task.__name__):
                camera = Mock(read=Mock(return_value=(True, frame)))
                keyboard = Mock(read=Mock(side_effect=[ord('c')] * steps + [ord('q')]))
                args = task.parse_args(['--manual-step', '--no-ros', '--res', '640', *extra])
                with patch.object(task, 'open_camera', return_value=(camera, 0)), \
                        patch.object(task, 'set_camera_resolution', return_value=(640, 480)), \
                        patch.object(task, 'TerminalKeyboard') as terminal, \
                        patch.object(turntable_grab, 'YoloDetector', return_value=no_material), \
                        patch.object(turntable_grab, 'create_material_detector', return_value=no_material), \
                        patch.object(ring_place_grab, 'create_material_detector', return_value=no_material), \
                        patch.object(ring_place, 'RingIdentityVision', return_value=Mock(
                            process=Mock(return_value=[]), labels=[], rois=[])), \
                        patch.object(STM32Protocol, 'connect') as connect:
                    terminal.return_value.__enter__.return_value = keyboard
                    flow = factory(args)
                    self.addCleanup(flow.close)
                    flow.show_window = False
                    flow.draw = Mock(return_value=frame)
                    if task is ring_place_grab:
                        flow.run()
                    else:
                        flow.run(keyboard)
                    self.assertEqual(getattr(flow, count_field), 3)
                    connect.assert_not_called()
                    camera.read.assert_called()

    def test_stack_manual_progresses_even_when_no_base_is_visible(self):
        args = stack_place.parse_args([
            '--manual-step', '--first-round-colors', '2', '3', '4',
            '--first-round-positions', '1', '2', '3', '--slot-colors', '2', '3', '4',
        ])
        self.assertTrue(args.dry_run)
        flow = stack_place.StackPlaceFlow(args, stack_place.DryRunProtocol(), emit=Mock())
        flow.step([])
        flow.simulate_done()
        self.assertEqual((flow.phase, flow.place_count), ('SEND', 0))
        for count in (1, 2, 3):
            flow.step([])
            flow.simulate_done()
            self.assertEqual(flow.place_count, count)
        self.assertEqual((flow.place_count, flow.phase), (3, 'DONE'))
