import socket
import struct
import unittest
from types import SimpleNamespace
from unittest.mock import MagicMock, Mock, patch

from dora_can_v1 import can_frame, encode_mit, listen, offline_check


def sdk_fixture():
    motor_types = SimpleNamespace(DM8009='DM8009', DM4340='DM4340', DM4310='DM4310')
    return SimpleNamespace(
        MotorType=motor_types,
        Motor=lambda kind, tx, rx: SimpleNamespace(kind=kind, tx=tx, rx=rx),
        MITParam=lambda kp, kd, q, dq, tau: SimpleNamespace(kp=kp, kd=kd, q=q, dq=dq, tau=tau),
        CanPacketEncoder=SimpleNamespace(
            create_mit_control_command=Mock(side_effect=lambda motor, params:
                SimpleNamespace(send_can_id=motor.tx, data=[int(params.q < 0)] + [0] * 7))))


class DoraCANV1Tests(unittest.TestCase):
    def test_passive_without_motor_library(self):
        left, right = MagicMock(), MagicMock()
        left.__enter__.return_value = left
        right.__enter__.return_value = right
        raw = struct.pack('=IB3x', 0x18, 8) + bytes([8,127,103,0,0,0,0,0])
        left.recvmsg.return_value = (raw, [], 0, ('can0',))
        receive = Mock()
        with patch.multiple(socket,create=True,AF_CAN=29,CAN_RAW=1,SOL_CAN_RAW=101,
                            CAN_RAW_FD_FRAMES=5,CAN_RAW_FILTER=1), \
             patch.object(socket,'socket',side_effect=[left,right]), \
             patch('dora_can_v1.select.select',return_value=([left],[],[])), \
             patch('dora_can_v1.time.monotonic',side_effect=[0.,0.,0.,2.]):
            report = listen(None,seconds=1.,on_state=receive)
        self.assertEqual(report['can_frames_sent'],0)
        side,ident,q,status = receive.call_args[0]
        self.assertEqual((side,ident,status),('left',0x18,0))
        self.assertAlmostEqual(q,-.058175,places=5)
        for reader in (left,right):
            reader.send.assert_not_called()
            reader.sendto.assert_not_called()

    def test_dry_run_uses_v1_axes_and_official_encoder_without_socket(self):
        sdk = sdk_fixture()
        with patch.object(socket, 'socket', side_effect=AssertionError('unexpected socket')):
            report = offline_check(sdk)
        self.assertEqual(report['can_frames_sent'], 0)
        self.assertEqual(report['interfaces'], {'left': 'can0', 'right': 'can1'})
        self.assertEqual(report['encoded_packets'], 16)
        encoder = sdk.CanPacketEncoder.create_mit_control_command
        motor, params = encoder.call_args_list[7][0]
        self.assertEqual((motor.kind, motor.tx, motor.rx), ('DM4310', 8, 0x18))
        self.assertEqual((params.kp, params.kd, params.q, params.tau), (5., .1, 0., 0.))
        self.assertAlmostEqual(encoder.call_args_list[-1][0][1].q, -1.0472)

    def test_invalid_joint_never_reaches_the_encoder(self):
        sdk = sdk_fixture()
        for angles in ([0.] * 7, [0., 0., 0., float('nan'), 0., 0., 0., 0.],
                       [0., 0., 0., 2.5, 0., 0., 0., 0.]):
            with self.assertRaises(ValueError):
                encode_mit(sdk, 'left', angles)
        sdk.CanPacketEncoder.create_mit_control_command.assert_not_called()

    def test_passive_parser_requires_matching_standard_state_frames(self):
        data = b'\x11\x80\x00\x80\x08\x00\x25\x24'
        classic = struct.pack('=IB3x', 0x11, 8) + data
        fd = classic + bytes(56)
        self.assertEqual(can_frame(classic), (0x11, data))
        self.assertEqual(can_frame(fd), (0x11, data))
        for ident, length in ((0x11 | 0x40000000, 8), (0x11 | 0x80000000, 8),
                              (0x11 | 0x20000000, 8), (0x01, 8), (0x11, 7), (0x12, 8)):
            self.assertIsNone(can_frame(struct.pack('=IB3x', ident, length) + data))
        self.assertIsNone(can_frame(classic[:-1]))

    def test_listener_ignores_local_transmit_and_reports_missing_interface(self):
        sdk = sdk_fixture()
        decoder = Mock(return_value=SimpleNamespace(valid=True, position=.125))
        sdk.CanPacketDecoder = SimpleNamespace(parse_motor_state_data=decoder)
        left, right = MagicMock(), MagicMock()
        left.__enter__.return_value = left
        right.__enter__.return_value = right
        right.bind.side_effect = OSError('no device')
        raw = struct.pack('=IB3x', 0x11, 8) + b'\x11' + bytes(7)
        left.recvmsg.side_effect = [(raw, [], socket.MSG_DONTROUTE, ('can0',)),
                                    (raw, [], 0, ('can0',))]
        with patch.multiple(socket, create=True, AF_CAN=29, CAN_RAW=1, SOL_CAN_RAW=101,
                            CAN_RAW_FD_FRAMES=5, CAN_RAW_FILTER=1):
            with patch.object(socket, 'socket', side_effect=[left, right]):
                with patch('dora_can_v1.select.select', return_value=([left], [], [])):
                    with patch('dora_can_v1.time.monotonic', side_effect=[0., 0., 0., .1, .1, 2.]):
                        report = listen(sdk, seconds=1.)
        self.assertEqual(report['can_frames_sent'], 0)
        self.assertEqual(report['arms']['left']['feedback']['0x11'],
                         {'frames': 1, 'position_rad': .125, 'status_code': 1})
        self.assertIn('0x18', report['arms']['left']['missing_ids'])
        self.assertEqual(report['arms']['right']['socket_error'], 'no device')
        decoder.assert_called_once()
        left.send.assert_not_called()
        right.send.assert_not_called()

    def test_listener_can_swap_the_read_only_bus_binding(self):
        left, right = MagicMock(), MagicMock()
        left.__enter__.return_value = left
        right.__enter__.return_value = right
        with patch.multiple(socket, create=True, AF_CAN=29, CAN_RAW=1, SOL_CAN_RAW=101,
                            CAN_RAW_FD_FRAMES=5, CAN_RAW_FILTER=1):
            with patch.object(socket, 'socket', side_effect=[left, right]):
                report = listen(sdk_fixture(), seconds=0, swap_can=True)
        left.bind.assert_called_once_with(('can1',))
        right.bind.assert_called_once_with(('can0',))
        self.assertEqual(report['can_frames_sent'], 0)
