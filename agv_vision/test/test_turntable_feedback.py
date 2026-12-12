"""真实串口解析与转盘流程的完成反馈回归；不连接硬件。"""

import contextlib
import io
from pathlib import Path
import sys
import struct
from tempfile import TemporaryDirectory
import threading
import unittest
from unittest.mock import Mock, patch

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / 'test')]
from agv_vision.tasks import turntable_grab as turntable
from agv_vision.serial_protocol import McuState, STM32Protocol


class TurntableFeedbackTests(unittest.TestCase):
    def setUp(self):
        self.output = io.StringIO()
        redirect = contextlib.redirect_stdout(self.output)
        redirect.__enter__()
        self.addCleanup(redirect.__exit__, None, None, None)
        self.protocol = STM32Protocol()
        self.protocol._connected = True
        self.protocol._serial = Mock(is_open=True, write=Mock(side_effect=len))
        args = turntable.parse_args(['--seq', '421+123', '--no-ros'])
        with patch.object(turntable, 'YoloDetector'), patch.object(
                turntable, 'open_camera', side_effect=AssertionError('不能打开相机')):
            self.flow = turntable.MergeTurntableLoop(args, protocol=self.protocol)
        self.triplet = self.materials_around(12, -50)
        self.flow.detector.detect_all.return_value = self.triplet
        self.flow.detector.box_width_to_mm.side_effect = lambda box, _: (*box[:2], 200.)
        self.frame = np.zeros((480, 640, 3), np.uint8)
        gui = patch.object(turntable.cv2, 'destroyAllWindows')
        gui.start()
        self.addCleanup(gui.stop)

    def tearDown(self):
        self.flow.close()

    @staticmethod
    def materials_around(x, y):
        return [dict(color_id=color, cy=y + dy, box=(x + dx, y + dy, x + dx + 5, y + dy + 5))
                for color, dx, dy in [(4, 10, 0), (2, 0, 10), (1, -10, 0)]]

    def arm_current_target(self):
        self.assertEqual(self.flow.phase, turntable.PHASE_CRANE)
        self.assertFalse(self.flow._awaiting_grab_feedback)
        self.flow.step_frame(self.frame)
        self.assertFalse(self.flow._awaiting_grab_feedback)
        self.flow.step_frame(self.frame)
        self.assertTrue(self.flow._awaiting_grab_feedback)

    def observations(self, protocol=None):
        protocol = self.protocol if protocol is None else protocol
        frames = [entry.args[0] for entry in protocol._serial.write.call_args_list]
        self.assertTrue(all(frame[1] == 0x35 and len(frame) == 16 for frame in frames))
        return [struct.unpack('<BBBBhhhBB', frame[2:-2]) for frame in frames]

    def receive(self, when, copies=1):
        chunks = iter(bytes([value]) for value in STM32Protocol.RESP_CRANE_DONE * copies)

        def read(size):
            try:
                return next(chunks)
            except StopIteration:
                self.protocol._rx_running = False
                return b''

        self.protocol._serial.read.side_effect = read
        self.protocol._rx_running = True
        with patch.object(turntable.time, 'monotonic', return_value=when):
            self.protocol._rx_loop()

    def test_three_wire_feedbacks_advance_the_three_colors_in_order(self):
        for index, next_color in enumerate((2, 1, 1)):
            self.arm_current_target()
            self.receive(100. + index * 0.2)
            self.assertEqual((self.flow.done_count, self.flow._cur_target_color), (index + 1, next_color))
            self.assertFalse(self.protocol.is_crane_done)
        self.assertTrue(self.flow.step_frame(self.frame))
        visible = [(job, label, x, y) for _, job, flags, label, x, y, _, _, _ in self.observations()
                   if flags >> 4 == 1 and flags & 1]
        self.assertEqual(visible, [(1, 1, 22, -50), (2, 2, 12, -40), (3, 3, 2, -50)])
        self.assertEqual(self.flow.phase, turntable.PHASE_DONE)
        self.assertEqual(self.output.getvalue().count('🤏 抓取完成'), 3)

    def test_done_and_stale_flags_cannot_increase_count_beyond_three(self):
        for index in range(3):
            self.arm_current_target()
            self.receive(100. + index * 0.2)
        for _ in range(5):
            self.protocol.is_crane_done = True
            self.assertTrue(self.flow.step_frame(self.frame))
            self.flow._on_crane_done()
        self.receive(120., copies=3)
        self.assertEqual((self.flow.done_count, self.flow.grab_count), (3, 3))
        self.assertEqual(self.output.getvalue().count('🤏 抓取完成'), 3)

    def test_unsent_target_does_not_accept_feedback(self):
        self.receive(100.)
        self.assertEqual(self.flow.done_count, 0)
        self.flow.detector.detect_all.return_value = []
        self.flow.detector.detect_all.side_effect = None
        self.flow.step_frame(self.frame)
        self.receive(104.)
        self.assertEqual(self.flow.done_count, 0)
        self.assertEqual(self.flow.phase, turntable.PHASE_CRANE)

    def test_streams_filtered_moving_target_and_reports_a_missing_frame(self):
        self.flow.detector.detect_all.side_effect = [
            self.materials_around(x, 130)[:1] for x in (60, 70, 80)
        ] + [[], self.materials_around(95, 130)[:1]]
        for _ in range(5):
            self.flow.step_frame(self.frame)
        first, confirmed, moved, missed, recovered = self.observations()[::2]
        self.assertEqual(first[1:8], (1, 0x10, 1, 0, 0, 0, 1))
        self.assertEqual(confirmed[1:8], (1, 0x11, 1, 80, 130, 0, 1))
        self.assertTrue(80 < moved[4] < 90)
        self.assertEqual(missed[1:8], (1, 0x10, 1, 0, 0, 0, 1))
        self.assertTrue(recovered[2] & 1)

    def test_material_coordinates_project_back_to_box_center(self):
        converter = self.flow.converter
        u, v = round(converter.cx) + 40, round(converter.cy) - 20
        self.flow.detector.box_width_to_mm.side_effect = None
        self.flow.detector.box_width_to_mm.return_value = converter.material_pixel_to_mm(u, v, 30)
        xyz = self.flow._mat_xyz({'box': (u - 15, v - 15, u + 15, v + 15)})
        self.assertGreater(xyz[0], 0)
        self.assertLess(xyz[1], 0)
        self.assertEqual(self.flow._mm_to_pixel(*xyz), (u, v))

    def test_single_color_mode_does_not_send_another_colors_coordinates(self):
        args = turntable.parse_args(['--color', '3', '--no-ros'])
        self.flow = turntable.MergeTurntableLoop(args, protocol=self.protocol,
                                                 detector=self.flow.detector)
        self.flow.detector.detect_all.return_value = [dict(
            color_id=1, cy=200, box=(80, 130, 120, 170))]
        self.flow.step_frame(self.frame)
        self.flow.detector.detect_all.return_value.append(dict(
            color_id=3, cy=150, box=(80, 130, 120, 170)))
        self.flow.step_frame(self.frame)
        self.flow.step_frame(self.frame)
        self.assertEqual([entry[2:6] for entry in self.observations()[::2]],
                         [(0x10, 1, 0, 0), (0x10, 1, 0, 0), (0x11, 1, 80, 130)])

    def test_order_assigns_slots_in_sequence(self):
        args = turntable.parse_args(['--order', '1 5 6', '--no-ros'])
        flow = turntable.MergeTurntableLoop(args, protocol=self.protocol, detector=self.flow.detector)
        self.addCleanup(flow.close)
        self.assertEqual([flow.color_to_ring[color] for color in args.order], [1, 2, 3])

    def test_failed_coordinate_write_does_not_arm_completion(self):
        with patch.object(self.protocol, 'vision_obs_send', return_value=False):
            self.flow.step_frame(self.frame)
            self.flow.step_frame(self.frame)
        self.receive(100.)
        self.assertEqual(self.flow.done_count, 0)
        self.assertFalse(self.flow._awaiting_grab_feedback)

    def test_circle_requires_stable_triplet_and_uses_the_material_frame_number(self):
        self.flow.converter = turntable.CoordConverter(
            fx=200, fy=200, cx=320, cy=240, dist_coeffs=[0.] * 5)
        triplet = self.materials_around(360, 370)
        for material in triplet:
            material['cx'] = material['box'][0]
        self.flow.ros_pub = Mock()
        self.flow.detector.detect_all.side_effect = [
            triplet, triplet, triplet[:2], triplet, triplet, triplet,
        ]
        for frame_seq in range(253, 259):
            self.flow.step_frame(self.frame, frame_seq)
        observations = self.observations()
        self.assertEqual(len(observations), 12)
        self.assertTrue(all(obs[2] == 0x60 for obs in observations[1:-1:2]))
        self.assertEqual(observations[-2][:4], (2, 1, 0x11, 1))
        self.assertEqual(observations[-1], (2, 1, 0x61, 0, 40, 130, 0, 1, 0))
        center_logs = [call.args[0] for call in self.flow.ros_pub.publish.call_args_list
                       if 'type=6' in call.args[0] and 'xy=None' not in call.args[0]]
        self.assertEqual(center_logs, [
            'TX VISION_OBS(0x35) job=1 type=6 label=0 xy=(40.0, 130.0) -> SENT',
        ])

    def test_single_moving_block_estimates_center_but_static_block_does_not(self):
        for angle in [0.] * 8 + list(np.linspace(0, 2.1, 30)):
            x = 170 + 100 * np.cos(angle)
            y = 150 + 100 * np.sin(angle)
            self.flow.detector.detect_all.return_value = [
                dict(color_id=4, cy=y, box=(x, y, x + 5, y + 5))]
            self.flow.step_frame(self.frame)
        centers = self.observations()[1::2]
        self.assertTrue(all(entry[2] == 0x60 for entry in centers[:8]))
        self.assertEqual(centers[-1][2:6], (0x61, 0, 170, 150))
        self.assertEqual(centers[-1][0], self.observations()[-2][0])

    def test_triplet_preview_and_wire_share_center_despite_different_box_widths(self):
        self.flow.converter = turntable.CoordConverter(
            fx=240, fy=200, cx=320, cy=240, dist_coeffs=[0.] * 5)
        points = [(298, 90), (442, 90), (370, 270)]
        materials = [
            dict(color_id=color, cy=v, box=(u - half, v - half, u + half, v + half))
            for (u, v), color, half in zip(points, (4, 2, 1), (40, 54, 39))
        ]
        self.flow.detector.detect_all.return_value = materials
        self.flow.detector.box_width_to_mm.side_effect = (
            lambda box, converter: converter.material_pixel_to_mm(
                (box[0] + box[2]) / 2, (box[1] + box[3]) / 2, box[2] - box[0]))

        self.flow.step_frame(self.frame)
        first = self.flow.draw(self.frame)
        self.assertEqual(self.observations()[-1][2], 0x60)
        for u, v in points:
            np.testing.assert_array_equal(first[v, u], (0, 165, 255))

        for _ in range(2):
            self.flow.step_frame(self.frame)
        confirmed = self.flow.draw(self.frame)
        # 去畸变后的平面圆心在 (370,170) 像素，三框宽度的深度中位数为 137.5 mm。
        sent_xy = (29, -48)
        self.assertEqual(self.observations()[-1][4:6], sent_xy)
        u, v = self.flow.converter.project_target(*sent_xy, 137.5)
        np.testing.assert_array_equal(confirmed[v, u], (255, 230, 60))

        self.flow.detector.detect_all.return_value = []
        self.flow.step_frame(self.frame)
        missing = self.flow.draw(self.frame)
        for u, v in points:
            np.testing.assert_array_equal(missing[v, u], (0, 0, 0))

    def test_short_arc_recovers_exact_circle_center(self):
        for angle in np.linspace(0.2, 1.8, 12):
            x = 170 + 100 * np.cos(angle)
            y = 150 + 100 * np.sin(angle)
            self.flow.detector.detect_all.return_value = [
                dict(color_id=4, cy=y, box=(x, y, x + 5, y + 5))]
            self.flow.step_frame(self.frame)
        centers = self.observations()[1::2]
        self.assertEqual(centers[-1][2:6], (0x61, 0, 170, 150))

    def test_alignment_reads_maxsize_from_runtime_config(self):
        with TemporaryDirectory() as temp:
            path = Path(temp) / 'agv_runtime.yaml'
            path.write_text('turntable_vision:\n  MAXSIZE: 8.5\n', encoding='utf-8')
            with patch('agv_vision.runtime_config.find_runtime_config_path', return_value=path):
                flow = turntable.MergeTurntableLoop(self.flow.args, protocol=Mock(),
                                                    detector=self.flow.detector)
                self.addCleanup(flow.close)
        self.assertEqual(flow.max_size_mm, 8.5)

    def test_alignment_rejects_a_nearly_collinear_triplet(self):
        points = [(12., -50., 200.), (32., -50., 200.), (52., -49.9, 200.)]
        self.assertIsNone(self.flow._alignment_center(points))

    def test_duplicate_burst_and_debounce_cannot_complete_next_color(self):
        self.arm_current_target()
        self.receive(100., copies=4)
        self.assertEqual(self.flow.done_count, 1)
        self.arm_current_target()
        self.receive(100.02, copies=3)
        self.assertEqual(self.flow.done_count, 1)
        self.receive(100.06)
        self.assertEqual(self.flow.done_count, 2)

    def test_mcu_done_corroborates_fast_feedback_but_cannot_replace_it(self):
        self.arm_current_target()
        self.receive(100.)
        self.arm_current_target()
        self.protocol.on_mcu_state(McuState(3, 1, 8, 2, 2, 0, 0, 0, 0))
        self.assertEqual(self.flow.done_count, 1)
        self.receive(100.02)
        self.assertEqual(self.flow.done_count, 2)

    def test_four_group_task_maps_selected_batch_to_ordered_slots(self):
        args = turntable.parse_args(['--task', '412+321+214+312', '--batch', '2'])
        self.assertEqual((args.order, args.task_map), ([2, 1, 4], {2: 1, 1: 2, 4: 3}))
        with self.assertRaises(SystemExit), contextlib.redirect_stderr(io.StringIO()):
            turntable.parse_args(['--seq', '421+312'])

    def test_flag_only_feedback_uses_the_same_consumption_guard(self):
        self.arm_current_target()
        self.protocol.is_crane_done = True
        with patch.object(turntable.time, 'monotonic', return_value=100.):
            self.flow.step_frame(self.frame)
        self.assertFalse(self.protocol.is_crane_done)
        self.flow.step_frame(self.frame)
        self.assertEqual(self.flow.done_count, 1)

    def test_rx_during_coordinate_stream_is_serialized_and_consumed_once(self):
        self.arm_current_target()
        streaming, received, release = threading.Event(), threading.Event(), threading.Event()
        original_stream = self.flow._stream_target
        original_rx = self.flow._on_rx_data

        def blocked_stream(frame):
            streaming.set()
            if not release.wait(2.):
                raise RuntimeError('test stream timed out')
            return original_stream(frame)

        def notified(name, raw):
            received.set()
            original_rx(name, raw)

        self.flow._stream_target = blocked_stream
        self.protocol.on_rx_data = notified
        vision = threading.Thread(target=self.flow.step_frame, args=(self.frame,), daemon=True)
        receiver = threading.Thread(target=self.receive, args=(100.,), daemon=True)
        try:
            vision.start()
            self.assertTrue(streaming.wait(1.))
            receiver.start()
            self.assertTrue(received.wait(1.))
            self.assertEqual(self.flow.done_count, 0)
        finally:
            release.set()
            vision.join(2.)
            if receiver.ident is not None:
                receiver.join(2.)
        self.assertFalse(vision.is_alive())
        self.assertFalse(receiver.is_alive())
        self.assertEqual((self.flow.done_count, self.flow._cur_target_color), (1, 2))
        self.assertEqual(self.output.getvalue().count('🤏 抓取完成'), 1)

    def test_close_stops_serial_before_releasing_camera_and_is_idempotent(self):
        events = []
        self.protocol.disconnect = Mock(side_effect=lambda: events.append('serial'))
        self.flow.cap = Mock(release=Mock(side_effect=lambda: events.append('camera')))
        with patch.object(turntable.cv2, 'destroyAllWindows', side_effect=lambda: events.append('gui')):
            self.flow.close()
            self.flow.close()
        self.assertEqual(events, ['serial', 'camera', 'gui'])
        self.assertIsNone(self.protocol.on_rx_data)


class TurntableShutdownTests(unittest.TestCase):
    def test_ros_spin_thread_is_joined_before_node_destruction(self):
        publisher = turntable.RosSerialTxPublisher.__new__(turntable.RosSerialTxPublisher)
        events = []
        publisher._executor = Mock(shutdown=Mock(side_effect=lambda: events.append('stop')))
        publisher._spin_thread = Mock(is_alive=Mock(return_value=True),
                                      join=Mock(side_effect=lambda **kwargs: events.append('join')))
        publisher._node = Mock(destroy_node=Mock(side_effect=lambda: events.append('node')))
        publisher._rclpy = Mock(ok=Mock(return_value=True),
                                shutdown=Mock(side_effect=lambda: events.append('context')))
        publisher.shutdown()
        self.assertEqual(events, ['stop', 'join', 'node', 'context'])

    def test_keyboard_interrupt_still_closes_tuner(self):
        args = turntable.parse_args(['--seq', '421+123', '--no-ros', '--web-port', '0'])
        tuner = Mock(run=Mock(side_effect=KeyboardInterrupt))
        with patch.object(turntable, 'parse_args', return_value=args), \
                patch.object(turntable, 'MergeTurntableLoop', return_value=tuner), \
                contextlib.redirect_stdout(io.StringIO()):
            turntable.main()
        tuner.close.assert_called_once()


if __name__ == '__main__':
    unittest.main()
