"""直接启动单工位脚本时，应优先使用脚本所在的源码包。"""

from contextlib import redirect_stderr
import io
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
from agv_vision import paths
from agv_vision.tasks import ring_place, ring_place_grab, stack_place, turntable_grab


class TaskScriptEntrypointTests(unittest.TestCase):
    def test_all_tasks_validate_the_complete_order(self):
        for task in (turntable_grab, ring_place_grab, ring_place, stack_place):
            with self.subTest(task=task.__name__):
                code = '156+312+615+231'
                args = task.parse_args(['--manual-step', '--order', code])
                self.assertEqual(args.order, code)
                for invalid in ('156+312', '1 5 6', '156+312+615+221', '156+312+614+231',
                                '156+312+665+231', '156+312+６１５+231'):
                    with self.subTest(order=invalid), redirect_stderr(io.StringIO()):
                        with self.assertRaises(SystemExit) as error:
                            task.parse_args(['--manual-step', '--order', invalid])
                        self.assertEqual(error.exception.code, 2)

    def test_old_task_options_cannot_override_order(self):
        code = '156+312+615+231'
        for task, options in (
                (turntable_grab, ['--task ' + code, '--seq 156+123', '--color 1']),
                (ring_place_grab, ['--task-code ' + code, '--colors 1 5 6',
                                   '--positions 3 1 2', '--grab-colors 6 1 5']),
                (ring_place, ['--ring-order 3 1 2', '--colors 1 5 6', '--slot-colors 1 5 6']),
                (stack_place, ['--first-round-colors 1 5 6', '--first-round-positions 3 1 2',
                               '--slot-colors 6 1 5', '--order-colors 1 5 6', '--select-by-color'])):
            for option in options:
                with self.subTest(task=task.__name__, option=option), redirect_stderr(io.StringIO()):
                    with self.assertRaises(SystemExit) as error:
                        task.parse_args(['--manual-step', '--order', code, *option.split()])
                    self.assertEqual(error.exception.code, 2)

    @patch.object(paths, 'IS_JETSON', True)
    @patch.dict(os.environ, AGV_YOLO_MODEL='/old/best.onnx')
    def test_nx_material_defaults_share_v2_engine(self):
        engine = str(TASKS / 'data/close_range_finetune/best_close_range_v2.engine')
        self.assertEqual(paths.yolo_model_path(TASKS.parents[1]), engine)
        self.assertEqual(turntable_grab.parse_args(['--order', '124+123+124+123']).model, engine)
        self.assertEqual(ring_place_grab.parse_args([]).model, engine)
        args = '--dry-run --order 124+123+124+123'.split()
        self.assertEqual(stack_place.parse_args(args).model, engine)
        self.assertEqual(stack_place.parse_args(args + ['--model', 'custom.engine']).model,
                         'custom.engine')

    @patch.object(paths, 'IS_JETSON', True)
    def test_obstacles_only_select_a_dedicated_engine_when_present(self):
        with TemporaryDirectory() as root:
            model = Path(root) / 'models/black_cylinder_yolo26n.onnx'
            model.parent.mkdir()
            model.touch()
            self.assertEqual(paths.obstacle_model_path(root), str(model))
            model.with_suffix('.engine').touch()
            self.assertEqual(paths.obstacle_model_path(root), str(model.with_suffix('.engine')))
            with patch.object(paths, 'IS_JETSON', False):
                self.assertEqual(paths.obstacle_model_path(root), str(model))

    def test_connected_terminal_c_advances_even_without_a_detection(self):
        frame = np.zeros((480, 640, 3), dtype=np.uint8)
        for task, factory, extra, count_field, expected in (
                (turntable_grab, turntable_grab.MergeTurntableLoop, [], 'done_count', 2),
                (ring_place_grab, ring_place_grab.RingPlaceGrabTest, ['--ring-id-mode', 'tracking'], 'place_count', 1),
                (ring_place, ring_place.RingPlaceTest, [], 'place_count', 1)):
            with self.subTest(task=task.__name__):
                protocol = STM32Protocol()
                protocol._connected = True
                protocol._serial = Mock(is_open=True, write=Mock(side_effect=len))
                args = task.parse_args(['--no-ros', '--res', '640',
                                        '--order', '234+123+432+321', *extra])
                args.headless = True
                keyboard = Mock(read=Mock(side_effect=[ord('c'), ord(' '), ord('q')]))
                with patch.object(turntable_grab, 'YoloDetector'), \
                        patch.object(turntable_grab, 'create_material_detector'), \
                        patch.object(ring_place_grab, 'create_material_detector'), \
                        patch.object(ring_place, 'RingIdentityVision'), \
                        patch.object(task, 'TerminalKeyboard') as terminal:
                    terminal.return_value.__enter__.return_value = keyboard
                    flow = factory(args, protocol=protocol)
                    self.addCleanup(flow.close)
                    flow.cap = Mock(read=Mock(return_value=(True, frame)))
                    flow.show_window = False
                    flow.draw = Mock(return_value=frame)
                    flow.step_frame = Mock(return_value=False)
                    if task is ring_place_grab:
                        flow.run()
                    else:
                        flow.run(keyboard)
                    self.assertEqual(getattr(flow, count_field), expected)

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
                    self.assertIn('--order', result.stdout)

    def test_camera_manual_keys_advance_all_tasks_without_a_serial_connection(self):
        frame = np.zeros((480, 640, 3), dtype=np.uint8)
        no_material = Mock(detect_all=Mock(return_value=[]))
        for task, factory, extra, steps, count_field in (
                (turntable_grab, turntable_grab.MergeTurntableLoop, [], 3, 'done_count'),
                (ring_place, ring_place.RingPlaceTest, [], 4, 'place_count'),
                (ring_place_grab, ring_place_grab.RingPlaceGrabTest,
                 ['--ring-id-mode', 'tracking', '--headless'], 7, 'grab_count')):
            with self.subTest(task=task.__name__):
                camera = Mock(read=Mock(return_value=(True, frame)))
                keyboard = Mock(read=Mock(side_effect=[ord('c')] * steps + [ord('q')]))
                args = task.parse_args(['--manual-step', '--no-ros', '--res', '640',
                                        '--order', '234+123+432+321', *extra])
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
            '--manual-step', '--order', '234+123+234+123',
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
