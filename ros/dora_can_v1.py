"""Offline OpenArm 1.0 MIT encoding and receive-only SocketCAN inspection."""
from contextlib import ExitStack
import math
from pathlib import Path
import select
import socket
import struct
import time
import xml.etree.ElementTree as ET

from coordinator_core import joint_names


INTERFACES = {'left': 'can0', 'right': 'can1'}
MOTOR_TYPES = ('DM8009', 'DM8009', 'DM4340', 'DM4340',
               'DM4310', 'DM4310', 'DM4310', 'DM4310')
KP = (70., 70., 70., 60., 10., 10., 10., 5.)
KD = (2.75, 2.5, 2., 2., .7, .6, .5, .1)
GRIPPER_CLOSED = -1.0472
AXES = tuple(range(1, 9))
RX_IDS = tuple(axis + 0x10 for axis in AXES)


def motors(sdk):
    return {rx: sdk.Motor(getattr(sdk.MotorType, kind), axis, rx)
            for axis, rx, kind in zip(AXES, RX_IDS, MOTOR_TYPES)}


def encode_mit(sdk, side, angles):
    """Encode a candidate in memory using motor radians, including the gripper."""
    names = joint_names(side)
    model = ET.parse(str(Path(__file__).with_name('simulation_v1.urdf')))
    limits = []
    for name in names[:7]:
        limit = model.find("./joint[@name='{}']/limit".format(name))
        limits.append((float(limit.attrib['lower']), float(limit.attrib['upper'])))
    limits.append((GRIPPER_CLOSED, 0.))
    if len(angles) != len(limits) or any(
            type(q) not in (int, float) or not math.isfinite(q) or not low <= q <= high
            for q, (low, high) in zip(angles, limits)):
        raise ValueError('Expected eight finite OpenArm 1.0 motor angles within the model limits')
    output = []
    for axis, motor, q, kp, kd in zip(AXES, motors(sdk).values(), angles, KP, KD):
        packet = sdk.CanPacketEncoder.create_mit_control_command(
            motor, sdk.MITParam(kp, kd, q, 0., 0.))
        data = bytes(packet.data)
        if packet.send_can_id != axis or len(data) != 8:
            raise ValueError('Unexpected official MIT packet for axis {}'.format(axis))
        output.append((axis, data))
    return output


def offline_check(sdk):
    left = encode_mit(sdk, 'left', [0., 0., 0., 2., 0., 0., 0., 0.])
    right = encode_mit(sdk, 'right', [0., 0., 0., 2., 0., 0., 0., GRIPPER_CLOSED])
    if left[-1][1] == right[-1][1]:
        raise ValueError('The official encoder did not distinguish open and closed gripper samples')
    return {'interfaces': INTERFACES.copy(), 'encoded_packets': len(left) + len(right),
            'can_frames_sent': 0}


def can_frame(raw):
    if len(raw) not in (16, 72):
        return None
    can_id, length = struct.unpack_from('=IB', raw)
    if length == 8 and can_id in RX_IDS and raw[8] & 0x0f == can_id - 0x10:
        return can_id, raw[8:16]
    return None


def listen(sdk, seconds=5., on_position=None, *, swap_can=False, on_state=None):
    if not hasattr(socket, 'AF_CAN'):
        raise RuntimeError('SocketCAN is only available in the Ubuntu environment')
    by_id = motors(sdk) if sdk is not None else None
    interfaces = INTERFACES if not swap_can else {'left': INTERFACES['right'], 'right': INTERFACES['left']}
    report = {side: {'expected_interface': name, 'feedback': {}}
              for side, name in interfaces.items()}
    filters = b''.join(struct.pack('=II', rx, 0xe00007ff) for rx in RX_IDS)
    with ExitStack() as resources:
        readers = {}
        for side, name in interfaces.items():
            try:
                reader = resources.enter_context(socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW))
                reader.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FD_FRAMES, 1)
                reader.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, filters)
                reader.bind((name,))
                reader.setblocking(False)
                readers[reader] = side
            except OSError as error:
                report[side]['socket_error'] = str(error)
        deadline = time.monotonic() + seconds
        while readers and time.monotonic() < deadline:
            remaining = max(0., deadline - time.monotonic())
            readable, _, _ = select.select(list(readers), [], [], remaining)
            for reader in readable:
                side = readers[reader]
                try:
                    raw, _, flags, _ = reader.recvmsg(72)
                except BlockingIOError:
                    continue
                except OSError as error:
                    report[side]['socket_error'] = str(error)
                    del readers[reader]
                    continue
                if flags & (socket.MSG_DONTROUTE | socket.MSG_TRUNC):
                    continue
                frame = can_frame(raw)
                if frame is None:
                    continue
                can_id, data = frame
                if sdk is None:
                    # V1 DM4310/4340/8009: unsigned big-endian Q16 over ±12.5 rad.
                    # Same conversion as openarm_can::parse_motor_state_data.
                    position = int.from_bytes(data[1:3], 'big') / 65535. * 25. - 12.5
                else:
                    state = sdk.CanPacketDecoder.parse_motor_state_data(by_id[can_id], list(data))
                    if not state.valid:
                        continue
                    position = state.position
                if math.isfinite(position):
                    if on_state is not None:
                        on_state(side, can_id, position, data[0] >> 4)
                    if on_position is not None:
                        on_position(side, can_id, position)
                    ident = '0x{:02x}'.format(can_id)
                    feedback = report[side]['feedback']
                    feedback[ident] = {'frames': feedback.get(ident, {}).get('frames', 0) + 1,
                                       'position_rad': position, 'status_code': data[0] >> 4}
    for arm in report.values():
        arm['missing_ids'] = ['0x{:02x}'.format(rx) for rx in RX_IDS
                              if '0x{:02x}'.format(rx) not in arm['feedback']]
    return {'arms': report, 'sample_type': 'candidate_motor_state', 'can_frames_sent': 0}
