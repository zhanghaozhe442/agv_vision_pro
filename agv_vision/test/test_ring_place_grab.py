"""粗加工独立入口的 0x35 帧、消抖和完成反馈回归。"""

from pathlib import Path
import struct
import sys
import unittest
from unittest.mock import Mock, patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from agv_vision.ring_process_task import RingProcessTask
from agv_vision.serial_protocol import STM32Protocol
from agv_vision.tasks import ring_place_grab


class RingPlacementObservationTests(unittest.TestCase):
    def make_flow(self, flow_type):
        args = ring_place_grab.parse_args([
            '--colors', '4', '1', '2', '--positions', '3', '1', '2',
            '--ring-id-mode', 'tracking', '--res', '640',
        ])
        protocol = STM32Protocol()
        protocol._connected = True
        protocol._serial = Mock(is_open=True, write=Mock(side_effect=len))
        with patch.object(ring_place_grab, 'create_material_detector'), \
                patch('agv_vision.ring_process_task.RingIdentityVision'):
            flow = flow_type(args, protocol=protocol)
        self.addCleanup(flow.close)
        if flow_type is RingProcessTask:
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

    def center_ring(self, flow, protocol, observations):
        for _ in range(4):
            self.observe_rings(flow, observations, {2: (320, 240)})
        self.assertFalse(flow.centering.active)
        protocol.frame_seq = 0
        protocol._serial.write.reset_mock()

    def last_observation(self, protocol):
        packet = protocol._serial.write.call_args.args[0]
        self.assertEqual(packet[1], 0x35)
        self.assertEqual(len(packet), 16)
        seq, job, type_flags, label, x, y, yaw, station, reserved = struct.unpack(
            '<BBBBhhhBB', packet[2:-2])
        self.assertEqual(reserved, 0)
        return seq, job, type_flags, label, x, y, yaw, station

    def test_both_entry_points_center_ring_two_then_advance_in_task_order(self):
        for flow_type in (ring_place_grab.RingPlaceGrabTest, RingProcessTask):
            with self.subTest(flow=flow_type.__name__):
                flow, protocol, observations = self.make_flow(flow_type)
                target = (410, 255)
                for seq, point, count in (
                        (247, (326, 240), 0), (248, (326, 240), 0),
                        (249, (325, 235), 1), (249, (325, 235), 1),
                        (250, None, 0), (251, (320, 246), 0),
                        (252, (320, 240), 1), (253, (320, 240), 2),
                        (254, (320, 240), 3)):
                    protocol.is_crane_done = True
                    rings = {3: target}
                    if point is not None:
                        rings[2] = point
                    self.observe_rings(flow, observations, rings, frame_seq=seq)
                    self.assertEqual(self.last_observation(protocol)[1:4:2], (1, 2))
                    self.assertEqual(flow.centering.frames, count)
                    self.assertFalse(flow._waiting_done)
                    self.assertFalse(protocol.is_crane_done)
                    self.assertEqual(flow.place_count, 0)
                self.assertFalse(flow.centering.active)
                protocol.frame_seq = 0

                protocol.is_crane_done = True
                self.observe_rings(flow, observations, {3: target, 2: (315, 240)})
                self.assertEqual(self.last_observation(protocol), (1, 1, 0x20, 3, 0, 0, 0, 2))
                self.assertFalse(flow._waiting_done)
                protocol.is_crane_done = True
                self.observe_rings(flow, observations, {3: target, 2: (315, 240)})
                tx, ty, _ = flow.converter.ring_offset_to_mm(
                    target[0] - flow.detector.center_x, target[1] - flow.detector.center_y, 25)
                self.assertEqual(self.last_observation(protocol), (2, 1, 0x21, 3, round(tx), round(ty), 700, 2))
                self.assertTrue(flow._waiting_done)

                self.observe_rings(flow, observations, {2: (315, 240)})
                self.assertEqual(self.last_observation(protocol), (3, 1, 0x20, 3, 0, 0, 0, 2))
                protocol.is_crane_done = True
                self.observe_rings(flow, observations, {1: (150, 260)})
                self.assertEqual((flow.place_count, flow.target_ring), (1, 1))
                self.observe_rings(flow, observations, {1: (150, 260)})
                self.assertEqual(self.last_observation(protocol), (5, 2, 0x20, 1, 0, 0, 0, 2))

                flow.restart()
                self.observe_rings(flow, observations, {3: target})
                self.assertEqual(self.last_observation(protocol)[1:4], (1, 0x20, 2))

    def test_a_single_ring_position_jump_is_not_transmitted_as_visible(self):
        flow, protocol, observations = self.make_flow(RingProcessTask)
        self.center_ring(flow, protocol, observations)
        original, jumped = (410, 255), (160, 255)
        for point in (original, original, jumped, original):
            self.observe_rings(flow, observations, {3: point})
        packets = [call.args[0] for call in protocol._serial.write.call_args_list]
        self.assertEqual([packet[4] for packet in packets], [0x20, 0x21, 0x20, 0x21])
        self.assertEqual(packets[1][6:12], packets[3][6:12])

    def test_three_misses_require_reconfirmation_of_the_same_ring(self):
        flow, protocol, observations = self.make_flow(RingProcessTask)
        self.center_ring(flow, protocol, observations)
        target = {3: (410, 255)}
        for positions in (target, target, {}, {}, {}, target, target):
            self.observe_rings(flow, observations, positions)
        packets = [call.args[0] for call in protocol._serial.write.call_args_list]
        self.assertEqual([packet[4] for packet in packets],
                         [0x20, 0x21, 0x20, 0x20, 0x20, 0x20, 0x21])

    def test_headless_entry_point_steps_frames_and_closes_camera(self):
        flow, protocol, observations = self.make_flow(ring_place_grab.RingPlaceGrabTest)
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
        for flow_type in (ring_place_grab.RingPlaceGrabTest, RingProcessTask):
            with self.subTest(flow=flow_type.__name__):
                flow, protocol, _ = self.make_flow(flow_type)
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
                step(second)
                self.assertEqual(self.last_observation(protocol), (5, 2, 0x30, 2, 0, 0, 0, 3))
                step(second)
                self.assertEqual(self.last_observation(protocol), (6, 2, 0x31, 2, -80, 30, 0, 3))


if __name__ == '__main__':
    unittest.main()
