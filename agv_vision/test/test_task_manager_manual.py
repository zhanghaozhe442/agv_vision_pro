"""单元测试：验证 task_manager_node_manual 的手动按键推进状态机逻辑。"""

import contextlib
import io
import json
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from agv_vision import task_manager_node_manual as manager


class TaskManagerManualTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.modules = manager.load_tested_modules()

    def setUp(self):
        self.patches = []
        for module in self.modules[:3]:
            p = patch.object(module, 'open_camera', side_effect=AssertionError('集成任务不能打开独立相机'))
            p.start()
            self.patches.append(p)
            if hasattr(module, 'YoloDetector'):
                p = patch.object(module, 'YoloDetector')
                p.start()
                self.patches.append(p)
        from agv_vision import yolo_detector
        p = patch.object(yolo_detector, 'YoloDetector')
        p.start()
        self.patches.append(p)

        self.node = n = manager.TaskManagerNodeManual.__new__(manager.TaskManagerNodeManual)
        n.modules = self.modules
        n._bridge_connected = True
        n._disconnected_at = None
        n._last_connect_request = 0.0
        n.require_serial_bridge = True
        n.protocol = manager.BridgeProtocol(n)
        n.pub_serial_cmd = Mock()
        n.pub_qr_trigger = Mock()
        n.flow_log = Mock()
        n.get_logger = Mock(return_value=Mock())
        self.params = {
            'main_camera_res': 640,
            'tested_action_timeout_sec': 0.0,
            'tested_model_path': '/unused.onnx',
            'tested_stack_roi': [0, 0, 1920, 648],
            'nav_timeout_sec': 0.0,
            'send_nav_cmd': False,
            'require_serial_bridge': True,
            'skip_qr_wait': False,
            'enable_qr_scan': True,
            'qr_scan_timeout_sec': 6.0,
            'qr_min_consecutive': 2,
            'qr_use_main_camera': True,
            'task_code': '452+321+254+312',
            'qr_search_step_mm': 50,
            'qr_search_max': 10,
        }
        n.get_parameter = lambda name: SimpleNamespace(value=self.params[name])
        n.nav_timeout = 0.0
        n.send_nav_cmd = False
        n.skip_qr_wait = False
        n.enable_qr_scan = True
        n.qr_scan_timeout = 6.0
        n.qr_min_consecutive = 2
        n.qr_use_main_camera = True
        n.task_code = '452+321+254+312'
        n.qr_detector = Mock()
        n.qr_detector.is_scanning = False
        n.qr_detector.process_frame.return_value = (False, None)
        n.nav_targets = manager.load_navigation_targets()
        n._publish_status = Mock()
        n._publish_image = Mock()
        n._current_frame = np.zeros((480, 640, 3), dtype=np.uint8)
        n._frame_number = n._consumed_frame = 0
        self.assertTrue(n._apply_task_code(n.task_code))
        n.flow = n.stage = None
        n._car_reached = False
        n._manual_arrive_requested = False
        n._nav_start_time = 0.0
        n._current_nav_zone = 0
        n._nav_prompt_shown = False
        n._last_reminder_time = 0.0
        n._all_done_logged = False
        n._goto_qr_nav_sent = n._qr_arrived = n._qr_trigger_sent = False
        n._qr_scan_trigger_time, n._qr_search_count = 0.0, 0
        n._qr_last_raw = ''
        n.state = manager.STATE_IDLE

    def tearDown(self):
        for p in reversed(self.patches):
            p.stop()

    def test_navigation_uses_area1_field_coordinates_for_each_batch(self):
        node = self.node
        node.send_nav_cmd = True
        for zone, batch, command in (
            (1, 1, 'MOVE_ABS 1024 -102 0'),
            (2, 1, 'MOVE_ABS 76 -1097 0'),
            (3, 1, 'MOVE_ABS 1930 -1054 18000'),
            (2, 2, 'MOVE_ABS 109 -1081 0'),
            (3, 2, 'MOVE_ABS 1950 -1006 18000'),
            (4, 2, 'MOVE_ABS 4'),
            (0, 2, 'MOVE_ABS 0'),
        ):
            with self.subTest(zone=zone, batch=batch):
                node.pub_serial_cmd.reset_mock()
                node.current_batch = batch
                node._send_navigate(zone)
                self.assertEqual([call.args[0].data for call in node.pub_serial_cmd.publish.call_args_list],
                                 [command] * 10)

    def test_manual_key_press_transitions(self):
        n = self.node
        with contextlib.redirect_stdout(io.StringIO()):
            # 1. IDLE -> GOTO_QR
            n.state_machine_tick()
            self.assertEqual(n.state, manager.STATE_GOTO_QR)

            # 在 GOTO_QR 未按键前，不会推进
            n.state_machine_tick()
            self.assertEqual(n.state, manager.STATE_GOTO_QR)

            # 触发按键 -> 到达二维码区，触发扫码（仍停留在 GOTO_QR 等待扫出任务码）
            n.trigger_manual_arrive(source="测试按键")
            n.state_machine_tick()
            self.assertEqual(n.state, manager.STATE_GOTO_QR)
            self.assertTrue(n._qr_arrived)
            self.assertTrue(n._qr_trigger_sent)
            n.pub_qr_trigger.publish.assert_called_once()

            # 模拟扫码结果到达 -> 解析任务码并下发 QRCODE -> 前往原料区
            n.task_code = '412+321+214+312'
            self.assertTrue(n._apply_task_code(n.task_code))
            n.qr_result_callback(SimpleNamespace(detected=True, data='452+321+254+312'))
            self.assertEqual(n.state, manager.STATE_GOTO_MATERIAL)
            qr_cmds = [c.args[0].data for c in n.pub_serial_cmd.publish.call_args_list]
            self.assertEqual(qr_cmds.count('QRCODE 452+321+254+312'), 10)

            # 在 GOTO_MATERIAL 未按键前，等待
            n.state_machine_tick()
            self.assertEqual(n.state, manager.STATE_GOTO_MATERIAL)

            # 按键确认到达原料区 -> 进入 turntable 抓取
            n.trigger_manual_arrive(source="测试按键")
            n.state_machine_tick()
            self.assertEqual(n.state, 'b1_turntable')
            self.assertEqual(n.flow.args.order, '452+321+254+312')
            self.assertIsNotNone(n.flow)

            # 模拟 turntable 步骤完成
            n.flow.phase = 'DONE'
            n._finish_stage()
            # turntable 完成后应进入 GOTO_PROC1
            self.assertEqual(n.state, manager.STATE_GOTO_PROC1)

            # 在 GOTO_PROC1 未按键前，等待
            n.state_machine_tick()
            self.assertEqual(n.state, manager.STATE_GOTO_PROC1)

            # 按键确认到达粗加工区 -> 进入 process
            n.trigger_manual_arrive(source="测试按键")
            n.state_machine_tick()
            self.assertEqual(n.state, 'b1_process')
            self.assertEqual(n.flow.args.order, '452+321+254+312')

            # 模拟 process 步骤完成
            self.assertEqual(n.flow.place_colors, [4, 5, 2])
            n._finish_stage()
            # process 完成后进入 GOTO_REPO1
            self.assertEqual(n.state, manager.STATE_GOTO_REPO1)

            # 按键确认到达暂存区 -> 进入 repository
            n.trigger_manual_arrive(source="测试按键")
            n.state_machine_tick()
            self.assertEqual(n.state, 'b1_repository')
            self.assertEqual(n.flow.args.order, '452+321+254+312')

            # 模拟 repository 步骤完成
            self.assertEqual(n.flow.placement_colors, [4, 5, 2])
            self.assertEqual(n.flow.ring_seq, [3, 2, 1])
            n._finish_stage()
            # 第1轮暂存完成后，切换到批次 2，前往原料区
            self.assertEqual(n.current_batch, 2)
            self.assertEqual(n.state, manager.STATE_GOTO_MATERIAL)

            # 按键确认到达原料区 (第2批) -> 进入 turntable
            n.trigger_manual_arrive(source="测试按键")
            n.state_machine_tick()
            self.assertEqual(n.state, 'b2_turntable')
            self.assertEqual(n.flow.args.order, '452+321+254+312')

            # 模拟第2批 turntable 完成
            self.assertEqual(n.flow.order, [2, 5, 4])
            n._finish_stage()
            self.assertEqual(n.state, manager.STATE_GOTO_PROC2)

            # 按键确认到达粗加工区 (第2批) -> 进入 process
            n.trigger_manual_arrive(source="测试按键")
            n.state_machine_tick()
            self.assertEqual(n.state, 'b2_process')
            self.assertEqual(n.flow.args.order, '452+321+254+312')

            # 模拟第2批 process 完成
            self.assertEqual(n.flow.place_colors, [2, 5, 4])
            self.assertEqual(n.flow.place_order, (3, 1, 2))
            n._finish_stage()
            self.assertEqual(n.state, manager.STATE_GOTO_REPO2)

            # 按键确认到达暂存区 (第2批码垛) -> 进入 stack
            n.trigger_manual_arrive(source="测试按键")
            n.state_machine_tick()
            self.assertEqual(n.state, 'b2_stack')
            self.assertEqual(n.flow.args.order, '452+321+254+312')

            # 模拟第2批 stack 完成
            n._finish_stage()
            self.assertEqual(n.state, manager.STATE_GOTO_START)

            # 按键确认返回起点 -> ALL_DONE
            n.trigger_manual_arrive(source="测试按键")
            n.state_machine_tick()
            self.assertEqual(n.state, manager.STATE_ALL_DONE)

    def mcu_state(self, station, case, job=1, done=0, error=0, rx_time_ns=0):
        data = dict(phase=4, station=station, case=case, job=job, done=done,
                    error=error, nav=0, owner=0, path_id=0, rx_time_ns=rx_time_ns)
        self.node._mcu_task_state_callback(SimpleNamespace(data=json.dumps(data)))

    def test_stack_uses_order_for_first_layer_rings_and_matches_car_slots(self):
        n = self.node
        self.assertTrue(n._apply_task_code('452+231+524+312'))
        n.current_batch = 2
        n._start_stage('stack')
        flow = n.flow
        self.assertEqual(flow.args.first_round_positions, [2, 3, 1])
        self.assertEqual(flow.ring_colors, (2, 4, 5))
        self.assertEqual((flow.target_ring, flow.color, flow.slot), (1, 2, 2))
        self.assertEqual((flow.phase, flow.detection_color), ('ALIGN', 4))
        n.pub_serial_cmd.publish.reset_mock()
        cx, cy = 320., 240.
        reference = [(dict(color_id=4, cx=cx, cy=cy), (0., 0., 200.))]
        flow.step(reference)
        n.pub_serial_cmd.publish.assert_not_called()
        for seq in range(2, 5):
            flow.step(reference)
            self.assertEqual(n.pub_serial_cmd.publish.call_args.args[0].data,
                             f'VISION_OBS {seq} 1 4 1 3 0 0 0 5')
        self.assertEqual(flow.phase, 'ALIGN')
        self.mcu_state(5, 1)
        self.assertEqual((flow.phase, flow.detection_color), ('SEND', 2))
        target = [(dict(color_id=2, cx=50., cy=60.), (10., -20., 200.))]
        n.pub_serial_cmd.publish.reset_mock()
        flow.step(target)
        n.pub_serial_cmd.publish.assert_not_called()
        flow.step(target)
        self.assertEqual(n.pub_serial_cmd.publish.call_args.args[0].data, 'VISION_OBS 6 1 4 1 2 10 -20 0 5')
        n.protocol.is_crane_done = True
        flow.step([])
        self.assertEqual((flow.target_ring, flow.color, flow.slot), (2, 4, 3))
        n.pub_serial_cmd.publish.reset_mock()
        flow.step(reference)
        n.pub_serial_cmd.publish.assert_not_called()

    def test_all_work_stages_use_native_320_camera_calibration(self):
        n = self.node
        self.params['main_camera_res'] = 320
        for stage in ('turntable', 'process', 'repository', 'stack'):
            with self.subTest(stage=stage):
                n._start_stage(stage)
                if stage != 'stack':
                    self.addCleanup(n.flow.close)
                self.assertEqual((n.flow.width, n.flow.height), (320, 240))
                self.assertEqual((n.flow.converter.fx, n.flow.converter.fy), (219.8405, 221.0568))
                self.assertEqual((n.flow.converter.cx, n.flow.converter.cy), (166.0506, 124.8607))
                np.testing.assert_array_equal(n.flow.converter.dist_coeffs,
                                              [-0.012977, -0.008466, -0.000407, -0.003271, 0.0])
        self.assertEqual(n.flow.args.roi, [0, 0, 320, 144])

        n._stage_preview.step_frame = Mock(return_value=False)
        n._stage_preview.draw = Mock()
        n._frame_number += 1
        n._step_stage()
        n._stage_preview.step_frame.assert_not_called()

        n._current_frame = np.zeros((240, 320, 3), dtype=np.uint8)
        n._frame_number += 1
        n._step_stage()
        self.assertIs(n._stage_preview.step_frame.call_args.args[0], n._current_frame)

    def test_turntable_verify_over_ros(self):
        n = self.node
        n._start_stage('turntable')
        flow = n.flow
        self.addCleanup(flow.close)
        flow.verify_points = [[10, 10], [20, 20], [30, 30]]
        flow.verify_size = [flow.width, flow.height]
        flow._awaiting_grab_feedback = True
        flow.detector.detect_all = Mock(return_value=[dict(color_id=4, box=(29, 29, 31, 31))])
        n.pub_serial_cmd.publish.reset_mock()
        n.grab_verify_callback(SimpleNamespace(data='39 2C 01 01 01 01 04 00 28 FF'))
        n._frame_number += 1
        n._step_stage()
        flow.detector.detect_all.assert_called_once()
        self.assertEqual([c.args[0].data for c in n.pub_serial_cmd.publish.call_args_list],
                         ['GRAB_VERIFY 1 1 1 1 4 0'])
        self.assertEqual(flow.done_count, 0)
        n.crane_done_callback(SimpleNamespace(data=True))
        self.assertEqual(flow.done_count, 1)

    def test_turntable_reports_only_current_material_per_frame(self):
        n = self.node
        n._start_stage('turntable')
        self.assertEqual(n.flow.phase, n.modules[0].PHASE_CRANE)
        n.flow.converter = n.modules[0].CoordConverter(
            fx=200, fy=200, cx=1, cy=60, dist_coeffs=[0.] * 5)
        materials = [dict(color_id=color, cx=x, cy=y, box=(x, y, x + 10, y + 10))
                     for color, x, y in ((4, 120, 30), (5, 180, 30), (2, 150, 60))]
        n.flow.detector.detect_all = Mock(return_value=[materials[1]])
        n.flow.detector.box_width_to_mm = Mock(side_effect=lambda box, _: (box[0], box[1] - 60, 200))
        n.pub_serial_cmd.publish.reset_mock()
        n._frame_number = 252
        n._step_stage()
        n.pub_serial_cmd.publish.assert_not_called()
        n.crane_done_callback(SimpleNamespace(data=True))
        self.assertEqual(n.flow.done_count, 0)

        n.flow.detector.detect_all.return_value = materials
        for seq in (253, 254):
            n._frame_number = seq
            n._step_stage()
        n.pub_serial_cmd.publish.reset_mock()
        n._frame_number = 255
        with patch.object(n.flow.converter, 'project_target', return_value=None) as project:
            n._step_stage()
        self.assertEqual([c.args[:2] for c in project.call_args_list], [(120, -30)])
        self.assertEqual([call.args[0].data for call in n.pub_serial_cmd.publish.call_args_list],
                         ['VISION_OBS 255 1 1 1 1 120 -30 0 1'])
        n.crane_done_callback(SimpleNamespace(data=True))
        n.flow.detector.detect_all.return_value = [materials[1]]
        n.pub_serial_cmd.publish.reset_mock()
        n._frame_number = 256
        n._step_stage()
        n.pub_serial_cmd.publish.assert_not_called()
        n._frame_number = 257
        n._step_stage()
        self.assertEqual(n.pub_serial_cmd.publish.call_args.args[0].data, 'VISION_OBS 1 2 1 1 2 180 -30 0 1')

    def test_placement_uses_mcu_state_and_finishes_without_camera_frames(self):
        n = self.node
        for stage, station in [('process', 2), ('repository', 4)]:
            n._start_stage(stage)
            flow = n.flow
            self.addCleanup(flow.close)
            n._stage_preview.draw = Mock(return_value=n._current_frame)
            flow.detector.process_frame = Mock(return_value={})
            flow._detect_slots = Mock(return_value={2: (0, 0), 3: (56, 78)})
            self.mcu_state(station, 0)
            for _ in range(7):
                n._frame_number += 1
                n._step_stage()
            self.assertEqual(n.pub_serial_cmd.publish.call_args.args[0].data,
                             f'VISION_OBS {n._frame_number} 1 2 1 2 0 0 0 {station}')
            self.mcu_state(station, 2, error=1)
            self.mcu_state(station, 2, rx_time_ns=1)
            self.mcu_state(5, 2)
            self.mcu_state(station, 2)
            self.assertTrue(flow.centering.active)
            with patch('agv_vision.tasks.ring_centering.time.monotonic', return_value=10.) as clock:
                n.crane_done_callback(SimpleNamespace(data=True))
                self.assertEqual(flow.place_count, 0)
                self.assertFalse(flow.centering.active)
                for _ in range(2):
                    n._frame_number += 1
                    n._step_stage()
                self.assertEqual(n.pub_serial_cmd.publish.call_args.args[0].data,
                                 f'VISION_OBS {n._frame_number} 1 2 1 3 56 78 0 {station}')
                for count in range(1, 4):
                    clock.return_value += 0.2
                    self.mcu_state(station, 4, count, count)
                    self.assertEqual(flow.place_count, count - 1)
                    n.crane_done_callback(SimpleNamespace(data=True))
                    self.assertEqual(flow.place_count, count)
            self.assertFalse(n.protocol.is_crane_done)
            if stage == 'process':
                self.assertEqual(flow.phase, 'grab')
                flow.material_detector.detect_all = Mock(return_value=[
                    dict(color_id=4, conf=.95, box=(20, 30, 40, 60))])
                flow.material_detector.box_width_to_mm = Mock(return_value=(20., -18., 200.))
                for _ in range(2):
                    n._frame_number += 1
                    n._step_stage()
                self.assertEqual(n.pub_serial_cmd.publish.call_args.args[0].data,
                                 f'VISION_OBS {n._frame_number} 1 3 1 1 20 -18 0 3')
                n.crane_done_callback(SimpleNamespace(data=True))
                self.assertEqual(flow.grab_count, 1)
            else:
                n._step_stage()
                self.assertIsNone(n.flow)
                self.assertEqual(n.current_batch, 2)

    def test_task_cmd_callback(self):
        n = self.node
        with contextlib.redirect_stdout(io.StringIO()):
            n.state = manager.STATE_GOTO_PROC1
            self.assertFalse(n._manual_arrive_requested)
            n._task_cmd_callback(SimpleNamespace(data='next'))
            self.assertTrue(n._manual_arrive_requested)
            self.assertTrue(n._check_nav_arrived())
            self.assertFalse(n._manual_arrive_requested)

    def test_connected_manual_steps_cover_all_stages_without_camera_frames(self):
        n = self.node
        for stage, keys, expected in (
                ('turntable', 'c C', manager.STATE_GOTO_PROC1),
                ('process', 'cccc ccc', manager.STATE_GOTO_REPO1),
                ('repository', 'cccc', manager.STATE_GOTO_MATERIAL),
                ('stack', 'cccc', manager.STATE_GOTO_START)):
            with self.subTest(stage=stage):
                n._start_stage(stage)
                flow = n.flow
                self.assertTrue(n.protocol.is_connected)
                n._manual_arrive_topic_callback(SimpleNamespace(data=True))
                n._step_stage()
                self.assertFalse(n._manual_arrive_requested)
                for i, key in enumerate(keys):
                    if i == 1:
                        n._task_cmd_callback(SimpleNamespace(data='step'))
                    else:
                        n._on_key_pressed(key)
                    n._step_stage()
                    if i < len(keys) - 1:
                        self.assertIs(n.flow, flow)
                    if stage == 'process' and i == 3:
                        self.assertEqual((flow.phase, flow.grab_count), ('grab', 0))
                    if stage == 'stack' and i == 0:
                        self.assertEqual((flow.phase, flow.place_count), ('SEND', 0))
                self.assertIsNone(n.flow)
                self.assertEqual(n.state, expected)
                self.assertFalse(n._manual_arrive_requested)
                self.assertFalse(n.protocol.is_crane_done)
                self.assertTrue(n.protocol.is_connected)

    def test_restart_key_restarts_current_vision_phase_and_clears_old_feedback(self):
        n = self.node
        for stage, steps, phase, counters in (
                ('process', 2, 'place', (0, 0)),
                ('process', 5, 'grab', (3, 0)),
                ('repository', 2, 'align', (0, None)),
                ('stack', 2, 'ALIGN', (0, None))):
            with self.subTest(stage=stage, phase=phase):
                n._start_stage(stage)
                flow = n.flow
                if stage == 'process':
                    self.addCleanup(flow.close)
                for _ in range(steps):
                    flow.simulate_done()
                n.protocol.is_crane_done = True
                n._frame_number += 1
                n.pub_serial_cmd.reset_mock()
                if stage == 'stack':
                    n._task_cmd_callback(SimpleNamespace(data='restart'))
                else:
                    n._on_key_pressed('R')
                n._step_stage()
                self.assertIs(n.flow, flow)
                self.assertEqual(flow.phase, phase)
                self.assertEqual((flow.place_count, getattr(flow, 'grab_count', None)), counters)
                self.assertEqual(n._consumed_frame, n._frame_number)
                self.assertFalse(n.protocol.is_crane_done)
                n.pub_serial_cmd.publish.assert_not_called()
                n.crane_done_callback(SimpleNamespace(data=True))
                self.assertEqual((flow.place_count, getattr(flow, 'grab_count', None)), counters)

    def test_manual_and_serial_completion_are_not_counted_twice(self):
        n = self.node
        n._start_stage('process')
        self.addCleanup(n.flow.close)
        self.mcu_state(2, 2)
        with patch('agv_vision.tasks.manual_step.time.monotonic_ns', return_value=10**9) as clock:
            n._on_key_pressed('c')
            n._step_stage()
            self.assertFalse(n.flow.centering.active)
            self.assertEqual(n.flow.place_count, 0)
            n.crane_done_callback(SimpleNamespace(data=True))
            self.assertEqual(n.flow.place_count, 0)
            clock.return_value += 500_000_000
            n._on_key_pressed('c')
            n._step_stage()
            n.crane_done_callback(SimpleNamespace(data=True))
            self.assertEqual(n.flow.place_count, 1)
            clock.return_value += 500_000_000
            with patch('agv_vision.tasks.ring_centering.time.monotonic', return_value=1e10):
                n.crane_done_callback(SimpleNamespace(data=True))
            self.assertEqual(n.flow.place_count, 2)
            n._on_key_pressed('c')
            n._step_stage()
            self.assertEqual(n.flow.place_count, 2)

    def test_ignore_arrival_during_stage(self):
        n = self.node
        with contextlib.redirect_stdout(io.StringIO()):
            n.state = 'b1_process'
            n.trigger_manual_arrive()
            self.assertFalse(n._manual_arrive_requested)

    def test_qr_main_camera_scan_and_invalid_retry(self):
        n = self.node
        with contextlib.redirect_stdout(io.StringIO()):
            n.state_machine_tick()
            n.trigger_manual_arrive(source='测试按键')
            n.state_machine_tick()
            self.assertEqual(n.state, manager.STATE_GOTO_QR)
            self.assertTrue(n._qr_arrived)

            # 非法任务码：继续保持扫码并重新触发
            n._frame_number = 1
            n.qr_detector.process_frame.return_value = (True, 'INVALID-QR')
            n.state_machine_tick()
            self.assertEqual(n.state, manager.STATE_GOTO_QR)
            self.assertEqual(n.pub_qr_trigger.publish.call_count, 2)

            # 合法任务码：解析更新批次颜色和环位，下发 STM32 并切换至原料区
            n._frame_number = 2
            n.qr_detector.process_frame.return_value = (True, ' 156+321+516+231\n')
            n.state_machine_tick()
            self.assertEqual(n.state, manager.STATE_GOTO_MATERIAL)
            self.assertEqual(n.batch1_colors, [1, 5, 6])
            self.assertEqual(n.batch1_positions, [3, 2, 1])
            self.assertEqual(n.batch2_colors, [5, 1, 6])
            self.assertEqual(n.batch2_positions, [2, 3, 1])
            qr_cmds = [c.args[0].data for c in n.pub_serial_cmd.publish.call_args_list]
            self.assertEqual(qr_cmds.count('QRCODE 156+321+516+231'), 10)

    def test_qr_timeout_retrigger_and_fallback_cmd(self):
        n = self.node
        with contextlib.redirect_stdout(io.StringIO()):
            n.state_machine_tick()
            n.trigger_manual_arrive(source='测试按键')
            n.state_machine_tick()
            n._qr_scan_trigger_time -= 10.0
            n.state_machine_tick()
            self.assertEqual(n._qr_search_count, 1)
            self.assertEqual(n.pub_qr_trigger.publish.call_count, 2)

            n._task_cmd_callback(SimpleNamespace(data='fallback'))
            self.assertEqual(n.state, manager.STATE_GOTO_MATERIAL)

    def test_qr_disabled_uses_fixed_task_code(self):
        n = self.node
        n.enable_qr_scan = False
        with contextlib.redirect_stdout(io.StringIO()):
            n.state_machine_tick()
            n.trigger_manual_arrive(source='测试按键')
            n.state_machine_tick()
            self.assertEqual(n.state, manager.STATE_GOTO_MATERIAL)

    def test_crane_done_updates_turntable_and_non_turntable_stages(self):
        n = self.node
        with contextlib.redirect_stdout(io.StringIO()):
            n.state_machine_tick()
            n.trigger_manual_arrive(source='测试按键')
            n.state_machine_tick()
            n.qr_result_callback(SimpleNamespace(detected=True, data='452+321+254+312'))
            n.trigger_manual_arrive(source='测试按键')
            n.state_machine_tick()
            self.assertEqual(n.state, 'b1_turntable')

            # 本件尚未发送观测时，旧完成帧不能触发换色。
            n.crane_done_callback(SimpleNamespace(data=True))
            self.assertFalse(n.protocol.is_crane_done)
            self.assertEqual(n.flow.done_count, 0)

            tt = n.modules[0]
            n.flow.phase = tt.PHASE_CRANE
            n.flow._awaiting_grab_feedback = True
            n.flow._last_crane_rx_t = 0.0
            n.crane_done_callback(SimpleNamespace(data=True))
            self.assertEqual(n.flow.done_count, 1)

            n._start_stage('process')
            self.addCleanup(n.flow.close)
            n.crane_done_callback(SimpleNamespace(data=True))
            self.assertFalse(n.protocol.is_crane_done)
            self.assertEqual(n.flow.place_count, 0)


if __name__ == '__main__':
    unittest.main()
