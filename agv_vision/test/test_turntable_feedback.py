"""真实串口解析与转盘流程的完成反馈回归；不连接硬件。"""

import contextlib
import io
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import threading
import unittest
from unittest.mock import Mock, call, patch

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / 'test')]
from agv_vision.tasks import turntable_grab as turntable
from agv_vision.serial_protocol import STM32Protocol


class TurntableFeedbackTests(unittest.TestCase):
    def setUp(self):
        self.output = io.StringIO()
        redirect = contextlib.redirect_stdout(self.output)
        redirect.__enter__()
        self.addCleanup(redirect.__exit__, None, None, None)
        self.protocol = STM32Protocol()
        self.protocol._connected = True
        self.protocol._serial = Mock(is_open=True)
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
        if self.flow.phase == turntable.PHASE_TUNE:
            for _ in range(self.flow.stable_frames_required):
                self.flow.step_frame(self.frame)
        self.assertEqual(self.flow.phase, turntable.PHASE_CRANE)
        self.assertFalse(self.flow._awaiting_grab_feedback)
        self.flow.step_frame(self.frame)
        self.assertTrue(self.flow._awaiting_grab_feedback)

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
        with patch.object(turntable.time, 'time', return_value=when):
            self.protocol._rx_loop()

    def test_three_wire_feedbacks_advance_the_three_colors_in_order(self):
        with patch.object(self.protocol, 'rawdata_send', return_value=True) as send:
            self.arm_current_target()
            self.receive(100.)
            self.assertEqual((self.flow.done_count, self.flow._cur_target_color), (1, 2))
            self.assertFalse(self.protocol.is_crane_done)
            self.arm_current_target()
            self.receive(104.)
            self.assertEqual((self.flow.done_count, self.flow._cur_target_color), (2, 1))
            self.arm_current_target()
            self.receive(108.)
            self.assertTrue(self.flow.step_frame(self.frame))
            self.assertEqual(send.call_args_list,
                             [call(12, -50, 0)] * 3 + [call(22, -50, 1), call(12, -40, 2), call(2, -50, 3)])
        self.assertEqual(self.flow.phase, turntable.PHASE_DONE)
        self.assertEqual(self.output.getvalue().count('🤏 抓取完成'), 3)

    def test_done_and_stale_flags_cannot_increase_count_beyond_three(self):
        for index in range(3):
            self.arm_current_target()
            self.receive(100. + index * 4)
        for _ in range(5):
            self.protocol.is_crane_done = True
            self.assertTrue(self.flow.step_frame(self.frame))
            self.flow._on_crane_done(None)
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
        self.assertEqual(self.flow.phase, turntable.PHASE_TUNE)

    def test_streams_moving_target_on_first_frame_and_each_visible_frame(self):
        self.arm_current_target()
        other = dict(color_id=2, cy=300, box=(90, 280, 110, 320))
        first = dict(color_id=4, cy=150, box=(80, 130, 120, 170))
        moved = dict(color_id=4, cy=180, box=(110, 160, 150, 200))
        self.flow.args.smooth_alpha = 1.0
        self.flow.detector.detect_all.side_effect = [
            [first, other], [moved, other], [other], [first, other],
        ]
        self.flow.detector.box_width_to_mm.side_effect = [
            (40., -80., 200.), (65., -70., 200.), (40., -80., 200.),
        ]
        with patch.object(self.protocol, 'rawdata_send', return_value=True) as send:
            self.flow.step_frame(self.frame)
            send.assert_called_once_with(40, -80, 1)
            self.assertEqual(self.flow.done_count, 0)
            self.flow.step_frame(self.frame)
            send.assert_called_with(65, -70, 1)
            self.flow.step_frame(self.frame)
            self.assertEqual(send.call_count, 2)
            self.flow.step_frame(self.frame)
            send.assert_called_with(40, -80, 1)
            self.assertEqual(send.call_count, 3)

    def test_single_color_mode_does_not_send_another_colors_coordinates(self):
        args = turntable.parse_args(['--color', '3', '--no-ros'])
        protocol = Mock(is_connected=True, is_crane_done=False)
        protocol.rawdata_send.return_value = True
        flow = turntable.MergeTurntableLoop(args, protocol=protocol,
                                            detector=self.flow.detector)
        self.addCleanup(flow.close)
        flow._start_color_grab()
        flow.detector.detect_all.side_effect = None
        flow.detector.detect_all.return_value = [dict(
            color_id=1, cy=200, box=(80, 130, 120, 170))]
        flow.step_frame(self.frame)
        protocol.rawdata_send.assert_not_called()
        flow.detector.detect_all.return_value.append(dict(
            color_id=3, cy=150, box=(80, 130, 120, 170)))
        flow.step_frame(self.frame)
        protocol.rawdata_send.assert_called_once_with(80, 130, 1)

    def test_failed_coordinate_write_does_not_arm_completion(self):
        self.flow._start_color_grab()
        with patch.object(self.protocol, 'rawdata_send', return_value=False):
            self.flow.step_frame(self.frame)
        self.receive(100.)
        self.assertEqual(self.flow.done_count, 0)

    def test_alignment_targets_switch_from_one_to_two_to_three(self):
        mats = [dict(color_id=color, cy=y, box=(x, y, x + 10, y + 10))
                for color, x, y in [(4, 10, 20), (2, 50, 20), (1, 20, 50)]]
        self.flow.detector.detect_all.side_effect = [mats[:1]] * 4 + [mats[:2]] * 4 + [mats]
        with patch.object(self.protocol, 'rawdata_send', return_value=True) as send:
            for _ in range(9):
                self.flow.step_frame(self.frame)
                self.flow.draw(self.frame)
                self.assertEqual(self.flow.phase, turntable.PHASE_TUNE)
            self.assertEqual(send.call_args_list,
                             [call(10, 20, 0)] * 4 + [call(30, 20, 0)] * 4 + [call(30, 30, 0)])
            self.assertEqual(self.flow.detector.detect_all.call_count, 9)
            self.assertFalse(self.flow._awaiting_grab_feedback)

    def test_alignment_requires_three_stable_triplet_frames_and_ignores_early_feedback(self):
        self.flow.max_size_mm = 3.0
        first = self.materials_around(40, -80)
        self.flow.detector.detect_all.side_effect = [
            first, first, first[:2], first, first,
            self.materials_around(60, -80), self.materials_around(62, -80),
            self.materials_around(64, -80), self.materials_around(65, -80),
        ]
        self.assertEqual(self.flow.stable_frames_required, 3)
        with patch.object(self.protocol, 'rawdata_send', return_value=True) as send:
            for _ in range(8):
                self.flow.step_frame(self.frame)
                self.assertEqual(self.flow.phase, turntable.PHASE_TUNE)
            self.receive(100.)
            self.flow.step_frame(self.frame)
            self.assertEqual(self.flow.phase, turntable.PHASE_CRANE)
            self.assertTrue(all(args[0][2] == 0 for args in send.call_args_list))
            self.receive(104.)
            self.assertEqual(self.flow.done_count, 0)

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
        self.receive(101., copies=3)
        self.assertEqual(self.flow.done_count, 1)
        self.receive(104.)
        self.assertEqual(self.flow.done_count, 2)

    def test_flag_only_feedback_uses_the_same_consumption_guard(self):
        self.arm_current_target()
        self.protocol.is_crane_done = True
        with patch.object(turntable.time, 'time', return_value=100.):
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
        args = turntable.parse_args(['--no-ros', '--web-port', '0'])
        tuner = Mock(run=Mock(side_effect=KeyboardInterrupt))
        with patch.object(turntable, 'parse_args', return_value=args), \
                patch.object(turntable, 'MergeTurntableLoop', return_value=tuner), \
                contextlib.redirect_stdout(io.StringIO()):
            turntable.main()
        tuner.close.assert_called_once()


if __name__ == '__main__':
    unittest.main()
