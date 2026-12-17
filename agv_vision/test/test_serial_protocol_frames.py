"""公共0x31/0x33的14字节帧与普通10字节指令回归测试。"""

from pathlib import Path
import json
import struct
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from agv_vision.serial_protocol import STM32Protocol
from agv_vision.serial_bridge_node import SerialBridgeNode
from agv_vision import serial_protocol
from agv_vision.tasks.ring_protocol import RingSTM32Protocol
from agv_vision.tasks.stack_protocol import StackSTM32Protocol


class SerialProtocolFrameTest(unittest.TestCase):
    def protocol(self, cls=STM32Protocol):
        protocol = cls()
        protocol._connected = True
        protocol._serial = Mock(is_open=True)
        return protocol

    def frame(self, protocol, length, command):
        frame = bytes(protocol._serial.write.call_args.args[0])
        self.assertEqual(len(frame), length)
        self.assertEqual(frame[:2], bytes([0x39, command]))
        checksum = 0
        for byte in frame[1:-2]:
            checksum ^= byte
        self.assertEqual(frame[-2:], bytes([checksum, 0xff]))
        return frame

    def test_both_visual_commands_are_fourteen_bytes_at_all_entrypoints(self):
        for cls in (STM32Protocol, RingSTM32Protocol, StackSTM32Protocol):
            for yaw in (0., 0.125, -3.625, 17.12345):
                with self.subTest(cls=cls.__name__, yaw=yaw):
                    protocol = self.protocol(cls)
                    self.assertTrue(protocol.circle_centre_send(-32768, 32767, 3, yaw))
                    frame = self.frame(protocol, 14, 0x31)
                    x, y, ring, actual = struct.unpack('<hhHf', frame[2:-2])
                    self.assertEqual((x, y, ring), (-32768, 32767, 3))
                    self.assertAlmostEqual(actual, yaw, places=5)
                    self.assertTrue(protocol.rawdata_send(12, -50, 2, yaw))
                    frame = self.frame(protocol, 14, 0x33)
                    x, y, third, actual = struct.unpack('<hhHf', frame[2:-2])
                    self.assertEqual((x, y, third), (12, -50, 2))
                    self.assertAlmostEqual(actual, yaw, places=5)

    def test_ring_identifier_is_two_bytes_and_yaw_starts_at_byte_eight(self):
        protocol = self.protocol()
        protocol.circle_centre_send(15, -9, 3, -3.625)
        frame = self.frame(protocol, 14, 0x31)
        self.assertEqual(frame[6:8], bytes([0x03, 0x00]))
        self.assertEqual(struct.unpack('<f', frame[8:12])[0], -3.625)

    def test_existing_calls_default_yaw_to_zero_in_fourteen_byte_frames(self):
        protocol = self.protocol()
        protocol.rawdata_send(12, -50)
        frame = self.frame(protocol, 14, 0x33)
        self.assertEqual(struct.unpack('<hhHf', frame[2:-2]), (12, -50, 0, 0.))
        protocol.circle_centre_send(15, -9)
        frame = self.frame(protocol, 14, 0x31)
        self.assertEqual(struct.unpack('<hhHf', frame[2:-2]), (15, -9, 0, 0.))

    def test_other_commands_keep_ten_byte_frames(self):
        protocol = self.protocol()
        protocol.select_ring(2)
        self.frame(protocol, 10, 0x42)
        protocol.crane_execute(0)
        self.frame(protocol, 10, 0x44)
        protocol.car_rotate(-12, speed=0)
        self.frame(protocol, 10, 0x61)
        protocol.car_move_rel(12, -50)
        self.frame(protocol, 10, 0x22)

    def test_move_abs_bridge_sends_field_coordinates_and_legacy_start_and_storage(self):
        protocol = self.protocol()
        protocol._serial.write.return_value = 10
        node = SimpleNamespace(stm32=protocol, get_logger=Mock(return_value=Mock()))
        for command, expected in (
            ('MOVE_ABS 1024 -102 0', '39 21 00 04 9a ff 00 00 40 ff'),
            ('MOVE_ABS 76 -1097 0', '39 21 4c 00 b7 fb 00 00 21 ff'),
            ('MOVE_ABS 1930 -1054 18000', '39 21 8a 07 e2 fb 50 46 a3 ff'),
            ('MOVE_ABS 0', '39 21 00 00 00 00 00 00 21 ff'),
            ('MOVE_ABS 1', '39 21 01 00 00 00 00 00 20 ff'),
            ('MOVE_ABS 2', '39 21 02 00 00 00 00 00 23 ff'),
            ('MOVE_ABS 3', '39 21 03 00 00 00 00 00 22 ff'),
            ('MOVE_ABS 4', '39 21 04 00 00 00 00 00 25 ff'),
        ):
            with self.subTest(command=command):
                SerialBridgeNode.cmd_callback(node, SimpleNamespace(data=command))
                protocol._serial.write.assert_called_once()
                self.assertEqual(self.frame(protocol, 10, 0x21), bytes.fromhex(expected))
                protocol._serial.write.reset_mock()

    def test_move_abs_accepts_legacy_zones_and_rejects_ambiguous_or_invalid_coordinates(self):
        protocol = self.protocol()
        logger = Mock()
        node = SimpleNamespace(stm32=protocol, get_logger=lambda: logger)
        for command in ('MOVE_ABS 5', 'MOVE_ABS 0 0 0',
                        'MOVE_ABS 4 0 0', 'MOVE_ABS 32768 0 0', 'MOVE_ABS 30 -50 18001'):
            with self.subTest(command=command):
                SerialBridgeNode.cmd_callback(node, SimpleNamespace(data=command))
                logger.error.assert_called_once()
                logger.reset_mock()
        protocol._serial.write.assert_not_called()

    def test_rawdata_rejects_depth_or_invalid_index_before_writing(self):
        protocol = self.protocol()
        for target in (-1, 4, 375, 1.5):
            with self.subTest(target=target), self.assertRaises(ValueError):
                protocol.rawdata_send(12, -50, target)
        protocol._serial.write.assert_not_called()

    def test_rawdata_default_index_is_zero_at_common_entrypoints(self):
        for cls in (STM32Protocol, RingSTM32Protocol):
            protocol = self.protocol(cls)
            protocol.rawdata_send(12, -50, yaw_angle=0.125)
            frame = self.frame(protocol, 14, 0x33)
            self.assertEqual(struct.unpack('<hhHf', frame[2:-2]), (12, -50, 0, 0.125))

    def test_nonfinite_yaw_is_rejected_before_writing(self):
        protocol = self.protocol()
        for value in (float('nan'), float('inf')):
            with self.assertRaises(ValueError):
                protocol.rawdata_send(12, -50, 0, value)
            with self.assertRaises(ValueError):
                protocol.circle_centre_send(12, -50, 2, value)
        protocol._serial.write.assert_not_called()

    def test_vision_obs_is_sixteen_bytes_with_xy_and_yaw(self):
        protocol = self.protocol()
        protocol._serial.write.side_effect = len
        self.assertTrue(
            protocol.vision_obs_send(
                seq=12,
                job=2,
                target_type=2,
                flags=0x01,
                label=3,
                x_mm=-125,
                y_mm=340,
                yaw_cdeg=-1234,
                station=2,
            )
        )
        frame = self.frame(protocol, 16, 0x35)
        seq, job, type_flags, label, x, y, yaw, station, reserved = struct.unpack(
            '<BBBBhhhBB', frame[2:-2]
        )
        self.assertEqual(
            (seq, job, type_flags, label, x, y, yaw, station, reserved),
            (12, 2, 0x21, 3, -125, 340, -1234, 2, 0),
        )

    def test_vision_obs_rejects_out_of_range_yaw(self):
        protocol = self.protocol()
        for bad_yaw in (-18001, 18001, 1.5):
            with self.subTest(bad_yaw=bad_yaw):
                self.assertFalse(protocol.vision_obs_send(1, 1, 1, 1, 1, 0, 0,
                                                          yaw_cdeg=bad_yaw, station=1))
        protocol._serial.write.assert_not_called()

    def test_observe_wraps_out_of_range_yaw_deg_into_int16_cdeg_range(self):
        protocol = self.protocol()
        protocol._serial.write.side_effect = len
        protocol.begin_vision_frame((640, 480), sequence=1)
        for yaw_deg, expected_cdeg in ((180.0, 18000), (-180.0, -18000),
                                       (180.5, -17950), (270.0, -9000),
                                       (None, 32767), (float('nan'), 0)):
            with self.subTest(yaw_deg=yaw_deg):
                protocol._serial.write.reset_mock()
                self.assertTrue(protocol.observe(2, 1, 2, 2, xy=(10.0, -20.0), yaw_deg=yaw_deg))
                frame = self.frame(protocol, 16, 0x35)
                _, _, _, _, _, _, yaw_cdeg, _, _ = struct.unpack('<BBBBhhhBB', frame[2:-2])
                self.assertEqual(yaw_cdeg, expected_cdeg)

        protocol._serial.write.reset_mock()
        self.assertTrue(protocol.vision_obs_send(2, 1, 2, 1, 2, 10, -20, yaw_cdeg=32767, station=2))
        frame = self.frame(protocol, 16, 0x35)
        self.assertEqual(struct.unpack('<BBBBhhhBB', frame[2:-2])[6], 32767)

    def test_rx_buffer_resyncs_valid_frame_after_spurious_header(self):
        protocol = self.protocol()
        valid = bytearray.fromhex('39 29 04 02 02 01 00 00 03 00 05 00 00 FF')
        for value in valid[1:-2]:
            valid[-2] ^= value
        events = []
        protocol.on_rx_data = lambda name, raw: events.append((name, bytes(raw)))
        protocol._parse_rx_buffer(bytearray(b'\x39\x29' + bytes(valid)))
        self.assertIsNotNone(protocol.last_mcu_state)
        self.assertEqual((protocol.last_mcu_state.station, protocol.last_mcu_state.case), (2, 2))
        self.assertEqual(events, [
            ('unknown', b'\x39'),
            ('unknown', b'\x29'),
            ('mcu_state', bytes(valid)),
        ])

    def test_vision_obs_rejects_out_of_range_target_labels(self):
        protocol = self.protocol()
        for target_type, invalid_labels in ((1, (0, 4, 5, 6)), (2, (0, 4)),
                                             (3, (0, 4, 5, 6)), (4, (0, 4, 5, 6)),
                                             (6, (1, 2, 3))):
            for label in invalid_labels:
                with self.subTest(target_type=target_type, label=label):
                    self.assertFalse(protocol.vision_obs_send(1, 1, target_type, 0, label, 0, 0))
        protocol._serial.write.assert_not_called()

    def test_empty_observations_are_skipped_and_recovery_keeps_a_new_sequence(self):
        protocol = self.protocol()
        protocol._serial.write.side_effect = len
        protocol.begin_vision_frame((640, 480), 255)
        self.assertTrue(protocol.observe(5, 1, 4, 2, xy=(0, 0)))
        for seq in range(256, 384):
            protocol.begin_vision_frame((640, 480), seq)
            self.assertIsNone(protocol.observe(5, 1, 4, 2))
        self.assertFalse(protocol.vision_obs_send(127, 1, 4, 0, 2, 0, 0, 0, 5))
        protocol.begin_vision_frame((640, 480), 384)
        self.assertTrue(protocol.observe(5, 1, 4, 2, xy=(0, 0)))
        packets = [call.args[0] for call in protocol._serial.write.call_args_list]
        self.assertEqual([(packet[2], packet[4]) for packet in packets], [(255, 0x41), (0, 0x41)])

    def test_bridge_grab_verify_result(self):
        protocol = self.protocol()
        protocol._serial.write.side_effect = len
        node = SimpleNamespace(stm32=protocol, get_logger=Mock(return_value=Mock()))
        SerialBridgeNode.cmd_callback(node, SimpleNamespace(data='GRAB_VERIFY 1 1 2 2 4 0'))
        self.assertEqual(self.frame(protocol, 10, 0x37), bytes.fromhex('39 37 01 01 02 02 04 00 33 FF'))

    def test_bridge_sends_invisible_observation_with_target_label_and_zero_coordinates(self):
        protocol = self.protocol()
        protocol._serial.write.side_effect = len
        protocol.ring_shift_channel.block_visual = True
        node = SimpleNamespace(stm32=protocol, get_logger=Mock(return_value=Mock()))
        SerialBridgeNode.cmd_callback(node, SimpleNamespace(data='VISION_OBS 42 1 1 2 3 100 -50 120 1'))
        frame = self.frame(protocol, 16, 0x35)
        self.assertEqual(struct.unpack('<BBBBhhhBB', frame[2:-2]), (42, 1, 0x12, 3, 0, 0, 0, 1, 0))
        protocol._serial.write.reset_mock()
        SerialBridgeNode.cmd_callback(node, SimpleNamespace(data='RING_SHIFT 0 -260 6 1'))
        protocol._serial.write.assert_not_called()

    def test_mcu_task_state_publishes_valid_29_separately_from_heartbeat(self):
        protocol = self.protocol()
        node = SimpleNamespace(pub_mcu_task_state=Mock(), pub_mcu_state=Mock())
        protocol.on_mcu_state = lambda state: SerialBridgeNode._on_mcu_task_state(node, state)
        frame = bytearray.fromhex('39 29 04 02 02 01 00 00 03 00 05 00 00 FF')
        for value in frame[1:-2]:
            frame[-2] ^= value
        protocol._parse_rx_buffer(frame)
        state = json.loads(node.pub_mcu_task_state.publish.call_args.args[0].data)
        self.assertEqual((state['station'], state['case'], state['job'], state['done']), (2, 2, 1, 0))
        self.assertGreater(state['rx_time_ns'], 0)
        node.pub_mcu_state.publish.assert_not_called()

    def test_bridge_forwards_rejection_and_arrival_without_logging(self):
        protocol = self.protocol()
        node = SimpleNamespace(pub_rx=Mock(), get_logger=Mock())
        protocol.on_rx_data = lambda name, raw: SerialBridgeNode._on_rx_data(node, name, raw)
        rejected = bytes.fromhex('39 2A 01 02 00 00 03 00 00 00 00 00 2A FF')
        protocol._parse_rx_buffer(bytearray(rejected + protocol.RESP_MOVE_DONE))
        self.assertEqual((protocol.last_nav_ack.event, protocol.last_nav_ack.reason), (2, 3))
        self.assertTrue(protocol.is_car_reached)
        self.assertEqual([call.args[0].data for call in node.pub_rx.publish.call_args_list], [
            'nav_ack:39 2A 01 02 00 00 03 00 00 00 00 00 2A FF',
            'car_reached:39 FF FF 39',
        ])
        node.get_logger.assert_not_called()

    def test_bridge_serial_loop_does_not_write_when_rx_is_idle(self):
        protocol = self.protocol()
        protocol._rx_running = True
        readings = iter((0.05, 0.1, 0.15, 0.2, 0.3, 0.4))
        now = 0.0

        def idle_read(_length):
            nonlocal now
            now = next(readings, None)
            if now is None:
                protocol._rx_running = False
            return b''

        protocol._serial.read.side_effect = idle_read
        with patch.object(serial_protocol.time, 'monotonic', side_effect=lambda: now):
            protocol._rx_loop()
        protocol._serial.write.assert_not_called()

    def test_disconnected_protocol_does_not_write(self):
        protocol = self.protocol()
        protocol._connected = False
        self.assertFalse(protocol.circle_centre_send(1, 2, 3, 0.125))
        self.assertFalse(protocol.rawdata_send(1, 2, 3, 0.125))
        protocol._serial.write.assert_not_called()

    def test_rx_loop_flushes_short_unknown_bytes_and_recognizes_crane_done(self):
        protocol = self.protocol()
        events = []
        crane_cb = Mock()
        protocol.on_rx_data = lambda name, raw: events.append((name, bytes(raw)))
        protocol.on_crane_done = crane_cb

        # 1) 1-byte non-4B feedback + idle timeout -> flushed as unknown immediately
        # 2) valid 4-byte 0x43 response -> triggers crane_done
        chunks = [b'\x43', b'', b'\x43', b'\xff', b'\xff', b'\x43']
        idx = 0

        def fake_read(_n):
            nonlocal idx
            if idx < len(chunks):
                b = chunks[idx]
                idx += 1
                return b
            protocol._rx_running = False
            return b''

        protocol._serial.read.side_effect = fake_read
        protocol._rx_running = True
        protocol._rx_loop()

        self.assertEqual(events, [
            ('unknown', b'\x43'),
            ('crane_done', bytes([0x43, 0xff, 0xff, 0x43])),
        ])
        crane_cb.assert_called_once()
        self.assertTrue(protocol.is_crane_done)


if __name__ == '__main__':
    unittest.main()
