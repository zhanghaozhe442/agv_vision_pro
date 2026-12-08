"""粗加工放置和抓回的对中、串口坐标及完成回包回归。"""

from pathlib import Path
import struct
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock, patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from agv_vision.ring_process_task import RingProcessTask
from agv_vision.serial_protocol import STM32Protocol
from agv_vision.tasks import ring_place_grab


class RingPlacementAlignmentTests(unittest.TestCase):
    def make_flow(self, flow_type):
        args = ring_place_grab.parse_args([
            '--colors', '4', '1', '2', '--positions', '3', '1', '2',
            '--ring-id-mode', 'tracking', '--dz-center', '5', '-6',
        ])
        protocol = STM32Protocol()
        protocol._connected = True
        protocol._serial = Mock(is_open=True)
        with patch.object(ring_place_grab, 'create_material_detector'), \
                patch('agv_vision.ring_process_task.RingIdentityVision'):
            flow = flow_type(args, protocol=protocol)
        self.addCleanup(flow.close)
        if flow_type is RingProcessTask:
            flow.identity.status = 'confirmed ring observations'
            observations = flow.identity.process
        else:
            flow.slot_tracker = Mock(status='confirmed ring observations')
            observations = flow.slot_tracker.update

        result = dict(min_radius=25)
        flow.detector.process_frame = Mock(return_value=result)
        return flow, protocol, observations, result

    @staticmethod
    def observe(flow, observations, positions):
        observations.return_value = [dict(slot_id=ring, cx=x, cy=y)
                                     for ring, (x, y) in positions.items()]
        centres = list(positions.values())
        result = dict(detected=bool(centres), ring_count=len(centres), min_radius=25)
        if len(centres) > 1:
            result.update({f'centers_{len(centres)}': centres, 'yaw_angle': 7.0})
        elif centres:
            result['center_x'], result['center_y'] = centres[0]
        flow.detector.process_frame.return_value = result
        flow.step_frame(np.zeros((480, 640, 3), dtype=np.uint8))

    @staticmethod
    def last_packet(protocol):
        packet = protocol._serial.write.call_args.args[0]
        return packet[1], struct.unpack('<hhHf', packet[2:-2])

    def test_both_entry_points_gate_on_ring2_once_and_send_the_actual_target(self):
        for flow_type in (ring_place_grab.RingPlaceGrabTest, RingProcessTask):
            with self.subTest(flow=flow_type.__name__):
                flow, protocol, observations, result = self.make_flow(flow_type)
                centre = tuple(round(value) for value in flow._dz_center_px(result)[:2])
                target = (410, 255)
                protocol.is_crane_done = True  # 未发送本件坐标时，旧完成帧不能推进。
                self.observe(flow, observations, {2: (450, 250), 3: centre})
                self.assertEqual(flow.place_count, 0)
                for _ in range(2):
                    self.observe(flow, observations, {2: centre, 3: target})
                self.observe(flow, observations, {3: target})
                for _ in range(2):
                    self.observe(flow, observations, {2: centre, 3: target})
                protocol._serial.write.assert_not_called()

                self.observe(flow, observations, {2: centre, 3: target})
                tx, ty, _ = flow.converter.ring_offset_to_mm(
                    target[0] - flow.detector.center_x, target[1] - flow.detector.center_y, 25)
                self.assertEqual(self.last_packet(protocol), (0x31, (round(tx), round(ty), 1, 7.0)))
                self.assertEqual(protocol._serial.write.call_count, 1)
                self.assertTrue(flow._waiting_done)

                protocol.is_crane_done = True
                self.observe(flow, observations, {1: (150, 260)})
                self.assertEqual((flow.place_count, flow.target_ring), (1, 1))
                self.observe(flow, observations, {1: (150, 260)})
                self.assertEqual(protocol._serial.write.call_count, 2)
                self.assertEqual(self.last_packet(protocol)[1][2], 2)

                protocol.is_crane_done = True
                self.observe(flow, observations, {2: (480, 260)})
                self.observe(flow, observations, {2: (480, 260)})
                self.assertEqual(self.last_packet(protocol)[1][2], 3)
                protocol.is_crane_done = True
                self.observe(flow, observations, {})
                self.assertEqual((flow.place_count, flow.phase), (3, ring_place_grab.PHASE_GRAB))

    def test_configured_deadzone_applies_even_if_first_target_is_missing(self):
        with TemporaryDirectory() as temp:
            config = Path(temp) / 'agv_runtime.yaml'
            config.write_text('ring_place_grab:\n  DEADZONE: [12, 8]\n', encoding='utf-8')
            with patch('agv_vision.runtime_config.find_runtime_config_path', return_value=config):
                flow, protocol, observations, result = self.make_flow(ring_place_grab.RingPlaceGrabTest)

        cx, cy, _ = flow._dz_center_px(result)
        for _ in range(3):
            self.observe(flow, observations, {2: (round(cx + 5), round(cy + 3))})
        protocol._serial.write.assert_not_called()
        self.observe(flow, observations, {3: (400, 250)})
        protocol._serial.write.assert_called_once()

        flow.restart()
        self.observe(flow, observations, {3: (400, 250)})
        protocol._serial.write.assert_called_once()

    @staticmethod
    def material(color, x, y):
        return dict(color_id=color, conf=0.9, box=(x - 10, y - 10, x + 10, y + 10))

    def test_grab_aligns_only_the_ring2_material_and_switches_colors_on_feedback(self):
        for flow_type in (ring_place_grab.RingPlaceGrabTest, RingProcessTask):
            with self.subTest(flow=flow_type.__name__):
                flow, protocol, _, _ = self.make_flow(flow_type)
                flow.phase = ring_place_grab.PHASE_GRAB
                flow.place_count = len(flow.place_order)
                flow.target_ring = flow.grab_order[0]
                flow.material_detector.box_width_to_mm.side_effect = lambda box, _: (
                    (box[0] + box[2]) / 2.0 - 320, (box[1] + box[3]) / 2.0 - 240, 400.)
                frame = np.zeros((480, 640, 3), dtype=np.uint8)
                cx, cy, _ = flow._project_deadzone_px(400)
                reference = self.material(2, round(cx), round(cy))
                first = self.material(4, 410, 255)
                second = self.material(1, 240, 270)
                third = self.material(2, 350, 260)

                def step(*materials):
                    flow.material_detector.detect_all.return_value = list(materials)
                    return flow.step_frame(frame)

                protocol.is_crane_done = True
                for _ in range(3):
                    step(self.material(4, round(cx), round(cy)), third)
                self.assertEqual(flow.grab_count, 0)
                for _ in range(2):
                    step(reference, first)
                step(first)  # 2 号环的物块漏检，稳定计数重新开始。
                for _ in range(2):
                    step(reference, first)
                protocol._serial.write.assert_not_called()
                step(reference, first)
                self.assertEqual(flow.material_detector.detect_all.call_count, 9)
                self.assertEqual(self.last_packet(protocol), (0x33, (90, 15, 1, 0.0)))

                step(second)
                self.assertEqual((flow.grab_count, flow.target_ring), (0, 3))
                self.assertEqual(protocol._serial.write.call_count, 1)
                protocol.is_crane_done = True
                step(second)
                self.assertEqual((flow.grab_count, flow.target_ring), (1, 1))
                step(second)  # 换色后无需重新看到 2 号环的物块。
                self.assertEqual(self.last_packet(protocol), (0x33, (-80, 30, 2, 0.0)))
                protocol.is_crane_done = True
                step(third)
                step(third)
                self.assertEqual(self.last_packet(protocol), (0x33, (30, 20, 3, 0.0)))
                protocol.is_crane_done = True
                self.assertTrue(step())
                self.assertEqual((flow.grab_count, flow.phase), (3, ring_place_grab.PHASE_DONE))
                self.assertEqual(protocol._serial.write.call_count, 3)


if __name__ == '__main__':
    unittest.main()
