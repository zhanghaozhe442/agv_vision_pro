"""真实串口解析与转盘流程的完成反馈回归；不连接硬件。"""

import contextlib
import io
from pathlib import Path
import sys
import struct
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
        args = turntable.parse_args(['--order', '421+123+124+321', '--no-ros'])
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

    def verify_request(self, seq=1):
        raw = bytes([0x2C, seq, 1, 1, 1, 4, 0])
        self.protocol._parse_rx_buffer(bytearray([0x39, *raw, self.protocol._calc_xor(raw), 255]))

    def prepare_verify(self):
        self.flow.verify_points = [[10, 10], [20, 20], [30, 30]]
        self.flow.verify_size = [self.flow.width, self.flow.height]
        self.flow.verify_required = True
        self.arm_current_target()
        self.frame = np.zeros((self.flow.height, self.flow.width, 3), np.uint8)
        self.protocol._serial.write.reset_mock()

    def test_verify_any_point_including_edges_and_duplicate_requests(self):
        self.prepare_verify()
        self.receive(1)
        self.assertEqual(self.flow.done_count, 0)
        for seq, n in enumerate((10, 20, 30), 1):
            self.flow.detector.detect_all.return_value = [
                dict(color_id=4, box=(n, n, n+2, n+2)),
                dict(color_id=2, box=(8, 8, 12, 12))]
            self.verify_request(seq)
            self.flow.step_frame(self.frame)
            self.assertEqual(self.flow._verify_reply, (4, 0))
        self.assertEqual(self.protocol._serial.write.call_count, 3)
        self.verify_request(3)
        self.protocol._serial.write.assert_called_with(bytes.fromhex('39 37 03 01 01 01 04 00 31 FF'))
        self.protocol._parse_rx_buffer(bytearray(self.protocol.RESP_CRANE_DONE * 2))
        self.assertEqual(self.flow.done_count, 1)
        self.assertFalse(self.flow._verified)

    def test_verify_absent_ignores_other_colors_and_boxes_outside_points(self):
        self.prepare_verify()
        for seq, materials in enumerate((
                [], [dict(color_id=4, box=(11, 11, 19, 19))],
                [dict(color_id=2, box=(0, 0, 40, 40))]), 1):
            self.verify_request(seq)
            self.flow.detector.detect_all.return_value = materials
            self.flow.step_frame(self.frame, self.protocol.frame_seq)
            self.assertIsNone(self.flow._verify_reply)
            self.flow.step_frame(self.frame)
            self.assertEqual(self.flow._verify_reply, (0, 1))
            self.receive(2)
            self.assertEqual(self.flow.done_count, 0)

    def test_verify_miss_resumes_second_yellow_until_fresh_success(self):
        self.prepare_verify()
        self.verify_request()
        self.flow.detector.detect_all.return_value = [dict(color_id=4, box=(8, 8, 12, 12))]
        self.flow.step_frame(self.frame)
        self.protocol._parse_rx_buffer(bytearray(self.protocol.RESP_CRANE_DONE))
        self.flow.detector.detect_all.return_value = self.triplet
        self.arm_current_target()

        def request_yellow(seq):
            payload = bytes([0x2C, seq, 1, 2, 2, 2, 0])
            self.protocol._parse_rx_buffer(bytearray(
                [0x39, *payload, self.protocol._calc_xor(payload), 255]))

        request_yellow(5)
        self.flow.detector.detect_all.return_value = [dict(color_id=1, box=(28, 28, 32, 32))]
        self.flow.step_frame(self.frame)
        self.assertEqual(self.flow._verify_reply, (0, 1))
        self.assertIsNone(self.flow.last_mm)
        self.protocol._parse_rx_buffer(bytearray(self.protocol.RESP_CRANE_DONE))
        self.assertEqual((self.flow.done_count, self.flow._cur_target_color), (1, 2))
        self.flow.detector.detect_all.return_value = self.materials_around(150, 120)
        self.flow.step_frame(self.frame)
        self.assertEqual(self.flow._materials[1]['color_id'], 2)
        request_yellow(5)
        self.assertEqual(self.flow._verify_reply, (0, 1))
        self.protocol._serial.write.reset_mock()
        self.flow.step_frame(self.frame)
        self.flow.step_frame(self.frame)
        sent = self.observations()
        self.assertEqual(len(sent), 2)
        for _, job, flags, slot, x, y, *_ in sent:
            self.assertEqual((job, slot, flags & 1, x, y), (2, 2, 1, 150, 130))
        request_yellow(6)
        self.flow.detector.detect_all.return_value = [dict(color_id=2, box=(18, 18, 22, 22))]
        self.flow.step_frame(self.frame)
        self.assertEqual(self.flow._verify_reply, (2, 0))
        self.protocol._serial.write.reset_mock()
        self.flow.step_frame(self.frame)
        self.protocol._serial.write.assert_not_called()
        self.assertEqual(self.flow.done_count, 1)
        self.protocol._parse_rx_buffer(bytearray(self.protocol.RESP_CRANE_DONE))
        self.assertEqual(self.flow.done_count, 2)

    def test_verify_prints_all_points_and_result(self):
        self.prepare_verify()
        self.flow.detector.detect_all.return_value = [
            dict(color_id=color, box=(n-2, n-2, n+2, n+2))
            for color, n in [(4, 10), (2, 20), (1, 30)]]
        self.verify_request()
        self.flow.step_frame(self.frame)
        self.verify_request(2)
        self.flow.detector.detect_all.return_value = []
        self.flow.step_frame(self.frame)
        log = self.output.getvalue()
        for text in ('收到请求 0x2C', '点1(10,10)=绿，点2(20,20)=黄，点3(30,30)=红',
                     '抓取成功', '点1(10,10)=未检出', '抓取失败', 'result=01'):
            self.assertIn(text, log)

    def test_verify_missing_points_and_no_frame(self):
        self.prepare_verify()
        points = self.flow.verify_points
        self.flow.verify_points = [None] * 3
        self.verify_request()
        self.assertEqual(self.flow._verify_reply, (0, 4))
        self.flow.verify_points = points
        self.verify_request(2)
        self.flow._expire_verify(self.flow._verify_request)
        self.assertEqual(self.flow._verify_reply, (0, 4))
        self.receive(2)
        self.assertEqual(self.flow.done_count, 0)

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

    def test_streams_raw_moving_target_and_skips_a_missing_frame(self):
        self.flow.detector.detect_all.side_effect = [
            self.materials_around(x, 130)[:1] for x in (60, 70, 80)
        ] + [[], self.materials_around(95, 130)[:1]]
        for _ in range(5):
            self.flow.step_frame(self.frame)
        confirmed, moved, recovered = self.observations()
        self.assertEqual([o[0] for o in (confirmed, moved, recovered)], [2, 3, 5])
        self.assertEqual(confirmed[1:8], (1, 0x11, 1, 80, 130, 0, 1))
        self.assertEqual(moved[4:6], (90, 130))
        self.assertEqual(recovered[2:6], (0x11, 1, 105, 130))

    def test_material_coordinates_project_back_to_box_center(self):
        converter = self.flow.converter
        u, v = round(converter.cx) + 40, round(converter.cy) - 20
        self.flow.detector.box_width_to_mm.side_effect = None
        self.flow.detector.box_width_to_mm.return_value = converter.material_pixel_to_mm(u, v, 30)
        xyz = self.flow._mat_xyz({'box': (u - 15, v - 15, u + 15, v + 15)})
        self.assertGreater(xyz[0], 0)
        self.assertLess(xyz[1], 0)
        self.assertEqual(self.flow._mm_to_pixel(*xyz), (u, v))

    def test_other_colors_are_ignored_while_waiting_for_first_target(self):
        args = turntable.parse_args(['--order', '312+123+123+321', '--no-ros'])
        self.flow = turntable.MergeTurntableLoop(args, protocol=self.protocol,
                                                 detector=self.flow.detector)
        self.flow.detector.detect_all.return_value = [dict(
            color_id=1, cy=200, box=(80, 130, 120, 170))]
        self.flow.step_frame(self.frame)
        self.flow.detector.detect_all.return_value.append(dict(
            color_id=3, cy=150, box=(80, 130, 120, 170)))
        self.flow.step_frame(self.frame)
        self.flow.step_frame(self.frame)
        self.assertEqual([entry[2:6] for entry in self.observations()],
                         [(0x11, 1, 80, 130)])

    def test_order_assigns_slots_in_sequence(self):
        args = turntable.parse_args(['--order', '156+321+651+123', '--no-ros'])
        flow = turntable.MergeTurntableLoop(args, protocol=self.protocol, detector=self.flow.detector)
        self.addCleanup(flow.close)
        self.assertEqual(flow.order, [1, 5, 6])

    def test_failed_coordinate_write_does_not_arm_completion(self):
        with patch.object(self.protocol, 'vision_obs_send', return_value=False):
            self.flow.step_frame(self.frame)
            self.flow.step_frame(self.frame)
        self.receive(100.)
        self.assertEqual(self.flow.done_count, 0)
        self.assertFalse(self.flow._awaiting_grab_feedback)

    def test_first_job_reports_one_material_per_frame_even_with_three_blocks(self):
        self.flow.detector.detect_all.return_value = self.materials_around(60, 130)
        for seq in range(253, 259):
            self.flow.step_frame(self.frame, seq)
        observations = self.observations()
        self.assertEqual([o[0] for o in observations], [254, 255, 0, 1, 2])
        self.assertTrue(all(o[2] >> 4 == 1 for o in observations))
        self.assertEqual(observations[-1], (2, 1, 0x11, 1, 70, 130, 0, 1, 0))
        self.assertEqual(self.flow.detector.box_width_to_mm.call_count, 6)
        self.flow.draw(self.frame)

    def test_missing_after_fast_motion_never_extrapolates_even_with_old_options(self):
        args = turntable.parse_args(['--order', '421+123+124+321', '--smooth-alpha', '0.4',
                                     '--stable-frames', '3', '--no-ros'])
        flow = turntable.MergeTurntableLoop(args, protocol=self.protocol, detector=self.flow.detector)
        self.addCleanup(flow.close)
        flow.detector.detect_all.side_effect = [
            self.materials_around(x, 130)[:1] for x in (60, 70, 80, 90, 100, 90)
        ] + [[]]
        with patch.object(turntable.time, 'monotonic', return_value=1.) as clock:
            for _ in range(7):
                flow.step_frame(self.frame)
                clock.return_value += .04
        self.assertEqual([o[4] for o in self.observations()], [80, 90, 100, 110, 100])
        self.assertIsNone(flow.last_mm)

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
        args = turntable.parse_args(['--order', '412+321+214+312', '--batch', '2'])
        self.assertEqual((args.order, args.colors), ('412+321+214+312', [2, 1, 4]))
        with self.assertRaises(SystemExit), contextlib.redirect_stderr(io.StringIO()):
            turntable.parse_args(['--order', '421+312'])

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
        args = turntable.parse_args(['--order', '421+123+124+321', '--no-ros', '--web-port', '0'])
        tuner = Mock(run=Mock(side_effect=KeyboardInterrupt))
        with patch.object(turntable, 'parse_args', return_value=args), \
                patch.object(turntable, 'MergeTurntableLoop', return_value=tuner), \
                contextlib.redirect_stdout(io.StringIO()):
            turntable.main()
        tuner.close.assert_called_once()


if __name__ == '__main__':
    unittest.main()
