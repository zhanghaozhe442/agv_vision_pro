"""粗加工独立入口的 0x35 帧、消抖和完成反馈回归。"""

import json
from pathlib import Path
from tempfile import TemporaryDirectory
import struct
import sys
import unittest
from unittest.mock import Mock, patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from agv_vision.serial_protocol import McuState, STM32Protocol
from agv_vision.tasks import ring_place, ring_place_grab


class RingPlacementObservationTests(unittest.TestCase):
    def test_default_engine_ignores_old_model_environment(self):
        with patch.dict('os.environ', AGV_YOLO_MODEL='/old/best.onnx'):
            args = ring_place_grab.parse_args([])
        self.assertEqual(Path(args.model), Path(ring_place_grab.__file__).resolve().parent /
                         'data/close_range_finetune/best_close_range_v2.engine')
        self.assertEqual(ring_place_grab.parse_args(['--model', 'test.onnx']).model, 'test.onnx')

    def test_task_code_second_batch_starts_grab_without_serial(self):
        args = ring_place_grab.parse_args([
            '--order', '412+321+214+312', '--batch', '2', '--phase', 'grab',
            '--preview', '--res', '640', '--ring-cache-sec', '6'])
        with patch.object(ring_place_grab, 'create_material_detector'), \
                patch.object(ring_place_grab, 'open_camera', return_value=(Mock(), 2)), \
                patch.object(ring_place_grab, 'set_camera_resolution', return_value=(640, 480)), \
                patch.object(ring_place_grab, 'connect_serial') as connect:
            flow = ring_place_grab.RingPlaceGrabTest(args)
        self.addCleanup(flow.close)
        connect.assert_not_called()
        self.assertEqual(flow.grab_colors, [2, 1, 4])
        self.assertEqual(flow.grab_order, (3, 1, 2))
        self.assertEqual((flow.phase, flow.place_count, flow.target_ring), ('grab', 3, 3))
        self.assertFalse(flow.detector.color_detect)
        self.assertEqual(flow.identity.tracker.memory_seconds, 6.)
        flow.identity.labels = ['2']
        flow.restart()
        self.assertEqual(flow.identity.labels, [])
        self.assertEqual(flow.phase, 'place')

    def test_image_replay_outputs_observations_without_opening_hardware(self):
        with TemporaryDirectory() as folder:
            output = Path(folder) / 'result'
            with patch.object(ring_place_grab, 'open_camera') as camera, \
                    patch.object(ring_place_grab.STM32Protocol, 'connect') as connect, \
                    patch.object(ring_place_grab, 'create_material_detector'), \
                    patch('agv_vision.ring_digit_reader.RingDigitReader.load'), \
                    patch.object(ring_place_grab.cv2, 'imread', return_value=np.zeros((64, 64, 3), np.uint8)), \
                    patch.object(ring_place_grab, 'TerminalKeyboard'):
                ring_place_grab.main(['--image', 'test.png', '--output', str(output),
                                      '--no-ros', '--headless', '--frames', '2', '--res', '640'],
                                     ros_entry=True)
            camera.assert_not_called()
            connect.assert_not_called()
            report = json.loads(output.with_suffix('.json').read_text())
            self.assertTrue(report['preview'])
            self.assertFalse(report['serial_connected'])
            self.assertEqual((report['frames'], report['tx_count']), (2, 0))
            self.assertTrue(output.with_suffix('.png').is_file())

    def test_ros_entry_uses_configured_python_once(self):
        with patch.dict('os.environ', AGV_PYTHON_EXECUTABLE='/project/bin/python3'), \
                patch.object(ring_place_grab.os, 'execv', side_effect=SystemExit) as launch, \
                patch.object(ring_place_grab, 'main') as main:
            with self.assertRaises(SystemExit):
                ring_place_grab.cached_main()
            launch.assert_called_once_with('/project/bin/python3', ['/project/bin/python3', *sys.argv])
            with patch.object(sys, 'executable', '/project/bin/python3'):
                ring_place_grab.cached_main()
            main.assert_called_once_with(ros_entry=True)

    def test_ros_camera_defaults_and_explicit_port(self):
        default = ring_place_grab.parse_args([], ros_entry=True)
        self.assertEqual((default.camera, default.port, default.colors), (2, '/dev/ttyACM0', [4, 1, 2]))
        args = ring_place_grab.parse_args(['--camera', '0', '--serial-port', '/dev/ttyUSB0'])
        self.assertEqual((args.camera, args.port), (0, '/dev/ttyUSB0'))

    def test_row_search_preserves_original_coordinates_and_recovers_after_loss(self):
        detector = ring_place_grab.RingDetector(dict(
            center_x=960, center_y=540, max_radius=190, hough_scale=.5,
            min_group_circles=2, track_ring_row=True))
        frame = np.zeros((1080, 1920, 3), np.uint8)
        centers = [(420, 570), (960, 606), (1518, 633)]
        circles = [(x, y, r) for x, y in centers for r in (85, 170)]
        with patch.object(detector, '_detect_circles', return_value=circles) as detect:
            full = detector.process_frame(frame)
            top, bottom = detector._search_rows
            self.assertGreater(top, 0)
            self.assertLess(bottom, 540)
            detect.return_value = [(x, y - 2 * top, r) for x, y, r in circles]
            tracked = detector.process_frame(frame)
            self.assertEqual(detect.call_args.args[0].shape, (bottom - top, 960))
            for key in ('centers_3', 'circles', 'offset_y', 'yaw_angle', 'min_radius'):
                self.assertEqual(full[key], tracked[key])
            detect.return_value = []
            self.assertFalse(detector.process_frame(frame)['detected'])
            detector.process_frame(frame)
            self.assertEqual(detect.call_args.args[0].shape, (540, 960))

    def make_flow(self, mode='digits'):
        args = ring_place_grab.parse_args([
            '--order', '412+312+214+123',
            '--ring-id-mode', mode, '--res', '640',
        ])
        protocol = STM32Protocol()
        protocol._connected = True
        protocol._serial = Mock(is_open=True, write=Mock(side_effect=len))
        with patch.object(ring_place_grab, 'create_material_detector'), \
                patch.object(ring_place_grab, 'RingIdentityVision', wraps=ring_place_grab.RingIdentityVision) as identity:
            if mode == 'digits':
                identity.return_value = Mock(labels=[])
            flow = ring_place_grab.RingPlaceGrabTest(args, protocol=protocol)
        self.addCleanup(flow.close)
        if mode == 'digits':
            flow.identity.rois = []
            observations = flow.identity.process
        else:
            flow.slot_tracker = Mock(status='confirmed ring observations')
            observations = flow.slot_tracker.update
        flow.detector.process_frame = Mock()
        return flow, protocol, observations

    @staticmethod
    def observe_rings(flow, observations, positions, yaw=7.0, frame_seq=None):
        observations.return_value = [dict(slot_id=ring, cx=x, cy=y)
                                     for ring, (x, y) in positions.items()]
        centers = list(positions.values())
        result = dict(detected=bool(centers), ring_count=len(centers), min_radius=25)
        if len(centers) > 1:
            result.update({f'centers_{len(centers)}': centers, 'yaw_angle': yaw})
        elif centers:
            result['center_x'], result['center_y'] = centers[0]
        flow.detector.process_frame.return_value = result
        flow.step_frame(np.zeros((480, 640, 3), dtype=np.uint8), frame_seq=frame_seq)

    def last_observation(self, protocol):
        packet = protocol._serial.write.call_args.args[0]
        self.assertEqual(packet[1], 0x35)
        self.assertEqual(len(packet), 16)
        seq, job, type_flags, label, x, y, yaw, station, reserved = struct.unpack(
            '<BBBBhhhBB', packet[2:-2])
        self.assertEqual(reserved, 0)
        return seq, job, type_flags, label, x, y, yaw, station

    def test_both_id_modes_lock_ring_two_then_follow_task_order_on_crane_done(self):
        for mode in ('tracking', 'digits'):
            with self.subTest(mode=mode):
                flow, protocol, observations = self.make_flow(mode)
                def state(case, job=1, done=0):
                    protocol.on_mcu_state(McuState(4, 2, case, job, done, 0, 0, 0, 0))

                def complete():
                    protocol._parse_rx_buffer(bytearray(protocol.RESP_CRANE_DONE))

                rings = {1: (230, 225), 2: (320, 240), 3: (410, 255)}
                state(0)
                for _ in range(8):
                    self.observe_rings(flow, observations, {3: (410, 255), 2: (320, 240)})
                self.assertEqual(self.last_observation(protocol), (8, 1, 0x21, 2, 0, 0, 700, 2))
                self.assertTrue(flow.centering.active)
                state(2)
                self.assertTrue(flow.centering.active)
                with patch('agv_vision.tasks.ring_centering.time.monotonic', return_value=10.) as clock:
                    complete()
                    complete()
                    self.assertFalse(flow.centering.active)
                    self.assertEqual((flow.place_count, flow.target_ring), (0, 3))
                    self.assertTrue(flow._waiting_done)

                    for _ in range(2):
                        self.observe_rings(flow, observations, rings)
                    self.assertEqual(self.last_observation(protocol)[1:4], (1, 0x21, 3))

                    clock.return_value += 0.2
                    complete()
                    self.assertEqual((flow.place_count, flow.target_ring), (1, 1))
                    for _ in range(2):
                        self.observe_rings(flow, observations, rings)
                    self.assertEqual(self.last_observation(protocol)[1:4], (2, 0x21, 1))

                    clock.return_value += 0.2
                    complete()
                    self.assertEqual((flow.place_count, flow.target_ring), (2, 2))
                    for _ in range(2):
                        self.observe_rings(flow, observations, rings)
                    self.assertEqual(self.last_observation(protocol)[1:4], (3, 0x21, 2))

                    clock.return_value += 0.2
                    complete()
                self.assertEqual((flow.place_count, flow.phase), (3, 'grab'))
                self.assertFalse(flow._waiting_done)
                flow.restart()
                self.assertTrue(flow.centering.active)
                flow.detector.process_frame.reset_mock()
                protocol._serial.write.reset_mock()
                self.observe_rings(flow, observations, {3: (410, 255)})
                flow.detector.process_frame.assert_called_once()
                protocol._serial.write.assert_not_called()

    def test_a_single_ring_position_jump_is_not_transmitted_as_visible(self):
        flow, protocol, observations = self.make_flow()
        original, jumped = (410, 255), (160, 255)
        for point in (original, original, jumped, original):
            self.observe_rings(flow, observations, {2: point})
        packets = [call.args[0] for call in protocol._serial.write.call_args_list]
        self.assertEqual([(packet[2], packet[4]) for packet in packets], [(2, 0x21), (4, 0x21)])
        self.assertEqual(packets[0][6:12], packets[1][6:12])

    def test_three_misses_require_reconfirmation_of_the_same_ring(self):
        flow, protocol, observations = self.make_flow()
        target = {2: (410, 255)}
        for positions in (target, target, {}, {}, {}, target, target):
            self.observe_rings(flow, observations, positions)
        packets = [call.args[0] for call in protocol._serial.write.call_args_list]
        self.assertEqual([(packet[2], packet[4]) for packet in packets], [(2, 0x21), (7, 0x21)])

    def test_headless_entry_point_steps_frames_and_closes_camera(self):
        flow, protocol, observations = self.make_flow('tracking')
        flow.args.headless = True
        frame = np.zeros((480, 640, 3), dtype=np.uint8)
        flow.cap = Mock()
        flow.cap.read.return_value = (True, frame)
        flow.detector.process_frame.return_value = dict(detected=True, center_x=320, center_y=240)
        observations.return_value = [dict(slot_id=2, cx=320, cy=240)]
        keyboard = Mock(read=Mock(side_effect=(0xFF, ord('q'))))
        with patch.object(ring_place_grab, 'TerminalKeyboard') as terminal:
            terminal.return_value.__enter__.return_value = keyboard
            flow.run()
        flow.cap.release.assert_called_once()
        self.assertEqual(flow.cc_count, 1)
        self.assertFalse(protocol.is_connected)

    @staticmethod
    def material(color, x, y):
        return dict(color_id=color, conf=0.9, box=(x - 10, y - 10, x + 10, y + 10))

    def test_grab_flags_ambiguous_color_and_confirms_each_job(self):
        for mode in ('tracking', 'digits'):
            with self.subTest(mode=mode):
                flow, protocol, _ = self.make_flow(mode)
                flow.phase = ring_place_grab.PHASE_GRAB
                flow.place_count = len(flow.place_order)
                flow.material_detector.box_width_to_mm.side_effect = lambda box, _: (
                    (box[0] + box[2]) / 2.0 - 320, (box[1] + box[3]) / 2.0 - 240, 400.)
                frame = np.zeros((480, 640, 3), dtype=np.uint8)
                first = self.material(4, 410, 255)
                other = self.material(4, 240, 270)

                def step(*materials):
                    flow.material_detector.detect_all.return_value = list(materials)
                    return flow.step_frame(frame)

                step(first, other)
                self.assertEqual(self.last_observation(protocol), (1, 1, 0x34, 1, 0, 0, 0, 3))
                step(first)
                self.assertFalse(flow._waiting_done)
                step(first)
                self.assertEqual(self.last_observation(protocol), (3, 1, 0x31, 1, 90, 15, 0, 3))
                protocol.is_crane_done = True
                step()
                self.assertEqual((flow.grab_count, flow.target_ring), (1, 1))
                second = self.material(1, 240, 270)
                protocol._serial.write.reset_mock()
                step(second)
                protocol._serial.write.assert_not_called()
                step(second)
                self.assertEqual(self.last_observation(protocol), (6, 2, 0x31, 2, -80, 30, 0, 3))

    def test_ring_place_locks_ring_two_then_follows_task_order_on_crane_done(self):
        args = ring_place.parse_args(['--order', '412+312+214+123', '--res', '640', '--no-ros'])
        protocol = STM32Protocol()
        protocol._connected = True
        protocol._serial = Mock(is_open=True, write=Mock(side_effect=len))
        with patch.object(ring_place, 'RingIdentityVision') as identity:
            identity.return_value = Mock(labels=[], rois=[], status='ok')
            flow = ring_place.RingPlaceTest(args, protocol=protocol)
        self.addCleanup(flow.close)
        observations = flow.identity.process
        flow.detector.process_frame = Mock()
        rings = {1: (230, 225), 2: (320, 240), 3: (410, 255)}

        def complete():
            protocol._parse_rx_buffer(bytearray(protocol.RESP_CRANE_DONE))

        for _ in range(2):
            self.observe_rings(flow, observations, rings)
        self.assertEqual(self.last_observation(protocol)[1:4], (1, 0x21, 2))
        self.assertEqual(self.last_observation(protocol)[7], 4)
        self.assertTrue(flow.centering.active)

        with patch('agv_vision.tasks.ring_centering.time.monotonic', return_value=10.) as clock:
            complete()
            self.assertFalse(flow.centering.active)
            self.assertEqual((flow.place_count, flow.target_ring), (0, 3))

            for job, expected_ring in ((1, 3), (2, 1), (3, 2)):
                for _ in range(2):
                    self.observe_rings(flow, observations, rings)
                self.assertEqual(self.last_observation(protocol)[1:4], (job, 0x21, expected_ring))
                clock.return_value += 0.2
                complete()
                self.assertEqual(flow.place_count, job)
        self.assertEqual(flow.phase, ring_place.PHASE_DONE)


if __name__ == '__main__':
    unittest.main()
