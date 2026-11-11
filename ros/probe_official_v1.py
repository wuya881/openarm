"""Read-only comparison of official IK against this robot's actual v1 model.

ROS access is limited to three subscriptions, GetParameters and GetTime.
No publishers, actions, enable/stop services or CAN devices are created.
"""
import argparse
import asyncio
import hashlib
import json
import math
from pathlib import Path
import time

from coordinator_core import joint_names
from official_ik import OfficialIK
from vr_kinematics import FKModel, axis_angle, multiply, norm


async def snapshot(uri):
    import websockets
    topics = {'/joint_states', '/left_joint_trajectory_controller/controller_state',
              '/right_joint_trajectory_controller/controller_state'}
    samples = {}
    xml = None
    ros_clock = None
    async with websockets.connect(uri, open_timeout=5, max_size=8*1024*1024) as connection:
        for topic in topics:
            await connection.send(json.dumps(dict(op='subscribe', topic=topic, throttle_rate=50)))
        await connection.send(json.dumps(dict(op='call_service', id='readonly-description',
            service='/robot_state_publisher/get_parameters', args=dict(names=['robot_description']))))
        await connection.send(json.dumps(dict(op='call_service', id='readonly-clock',
            service='/rosapi/get_time', args={})))
        deadline = time.monotonic()+8
        while time.monotonic() < deadline:
            raw = await asyncio.wait_for(connection.recv(), max(.01, deadline-time.monotonic()))
            message = json.loads(raw)
            if message.get('op') == 'service_response' and message.get('id') == 'readonly-description':
                values = message.get('values', {}).get('values', [])
                if not message.get('result') or len(values) != 1 or values[0].get('type') != 4:
                    raise ValueError('Cannot read actual robot_description')
                xml = values[0]['string_value']
            elif message.get('op') == 'service_response' and message.get('id') == 'readonly-clock':
                value = message.get('values', {}).get('time', {})
                if not message.get('result') or 'sec' not in value:
                    raise ValueError('Cannot read ROS clock')
                ros_clock = (value['sec']+value.get('nanosec', 0)/1e9, time.monotonic())
            elif message.get('op') == 'publish' and message.get('topic') in topics:
                value = message['msg']
                stamp = value.get('header', {}).get('stamp', {})
                source = stamp.get('sec', 0)+stamp.get('nanosec', 0)/1e9
                ros_now = ros_clock[0]+time.monotonic()-ros_clock[1] if ros_clock else None
                if ros_now is not None and -.05 <= ros_now-source < .2:
                    samples[message['topic']] = (source, time.monotonic(), value)
            now = time.monotonic()
            if xml is not None and topics <= set(samples) and all(now-samples[t][1] < .15 for t in topics):
                states = samples['/joint_states'][2]
                names, positions = states['name'], states['position']
                if len(names) != len(set(names)) or len(names) != len(positions):
                    raise ValueError('JointState name/order invalid')
                measured = dict(zip(names, positions))
                reference = dict(measured)
                for arm in ('left', 'right'):
                    state = samples['/'+arm+'_joint_trajectory_controller/controller_state'][2]
                    q = state.get('reference', {}).get('positions') or state.get('desired', {}).get('positions')
                    if len(state['joint_names']) != 7 or set(state['joint_names']) != set(joint_names(arm)[:7]) or not q or len(q) != 7:
                        raise ValueError('Controller reference invalid')
                    reference.update(zip(state['joint_names'], q))
                for values in (measured, reference):
                    required = [n for arm in ('right', 'left') for n in joint_names(arm)]
                    if any(n not in values or not math.isfinite(values[n]) for n in required):
                        raise ValueError('Incomplete/nonfinite measured or reference joints')
                return xml, measured, reference
    raise TimeoutError('Fresh robot and controller snapshots not received')


def quaternion_distance(first, second):
    dot = abs(sum(a*b for a, b in zip(first, second))/(norm(first)*norm(second)))
    return 2*math.acos(max(0., min(1., dot)))


def compare(xml, measured, reference):
    import numpy as np
    fk = FKModel(xml)
    report = dict(mode='OFFICIAL_IK_READ_ONLY', actuator_commands_sent=0,
                  urdf_sha256=hashlib.sha256(xml.encode('utf8')).hexdigest(),
                  model='runtime OpenArm 1.0 URDF, numerical model without collision meshes',
                  cases=[])
    for arm in ('left', 'right'):
        solver = OfficialIK(xml, arm)
        expected_position, expected_rotation = fk.tcp(arm, measured)
        pose = solver.pose(measured)
        position_error = norm([pose[i]-expected_position[i] for i in range(3)])
        rotation_error = quaternion_distance([pose[4], pose[5], pose[6], pose[3]], expected_rotation)
        if position_error > 1e-5 or rotation_error > 1e-4:
            raise ValueError(f'Official v1 FK mismatch {arm}: {position_error} m, {rotation_error} rad')
        report.setdefault('fk', {})[arm] = dict(position_error_m=position_error, rotation_error_rad=rotation_error)
        cases = [('measured-neutral', measured, [0., 0., 0.], None),
                 ('reference-neutral', reference, [0., 0., 0.], None)]
        for axis in range(3):
            for sign in (-1., 1.):
                delta = [0., 0., 0.]
                delta[axis] = sign*.002
                cases.append((f'reference-xyz{axis}-{sign:+.0f}', reference, delta, None))
            turn = axis_angle([1. if i == axis else 0. for i in range(3)], .01)
            cases.append((f'reference-rotation{axis}', reference, [0., 0., 0.], turn))
        for label, seed, delta, turn in cases:
            result_report = dict(arm=arm, case=label, ok=False)
            try:
                solver.begin(seed)
                seed16 = solver.measured(seed)
                solver.kin.update_measured_state(solver.measured(measured))
                for side, offset in (('right', 0), ('left', 8)):
                    solver.kin.set_gripper(side, float(seed16[offset+7]))
                target = solver.pose(seed).copy()
                target[:3] += np.asarray(delta)
                if turn is not None:
                    rotation = multiply(turn, [target[4], target[5], target[6], target[3]])
                    target[3:] = [rotation[3], rotation[0], rotation[1], rotation[2]]
                previous = seed16.copy()
                elapsed = []
                for _ in range(40):
                    solver.kin.set_target(arm, target)
                    started = time.monotonic()
                    result = solver.kin.solve()
                    elapsed.append(time.monotonic()-started)
                    if result is None or np.asarray(result).shape != (16,) or not np.isfinite(result).all():
                        raise ValueError('Official IK returned no finite solution')
                    q = result[solver.offset:solver.offset+7]
                    if np.max(np.abs(q-previous[solver.offset:solver.offset+7])) > .3*.02+1e-4:
                        raise ValueError('Official IK command step exceeded 0.3 rad/s')
                    other = 8 if solver.offset == 0 else 0
                    if np.max(np.abs(result[other:other+7]-seed16[other:other+7])) > 1e-6:
                        raise ValueError('Inactive arm moved in numerical solution')
                    previous = result.copy()
                candidate = dict(seed)
                candidate.update(zip(solver.names, map(float, result[solver.offset:solver.offset+7])))
                reached = solver.pose(candidate)
                drift = float(np.max(np.abs(result[solver.offset:solver.offset+7]-seed16[solver.offset:solver.offset+7])))
                pe = norm([float(reached[i]-target[i]) for i in range(3)])
                re = quaternion_distance(list(reached[3:]), list(target[3:]))
                neutral = label.endswith('neutral')
                ok = pe < .0005 and re < .003 and (not neutral or drift < .0001)
                result_report.update(ok=ok, position_error_m=pe, rotation_error_rad=re,
                                     max_joint_change_rad=drift, solve_max_ms=max(elapsed)*1000)
            except (ValueError, RuntimeError) as error:
                result_report['error'] = str(error)
            report['cases'].append(result_report)
        solver.clear()
    report['passed'] = all(case['ok'] for case in report['cases'])
    report['note'] = 'Numerical FK/IK only. Collision, physical tracking and controller handover remain to be verified.'
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--rosbridge', default='ws://127.0.0.1:9090')
    parser.add_argument('--snapshot', help='Offline JSON containing xml, measured, reference')
    args = parser.parse_args()
    try:
        if args.snapshot:
            data = json.loads(Path(args.snapshot).read_text(encoding='utf8'))
            data = data['xml'], data['measured'], data['reference']
        else:
            data = asyncio.run(snapshot(args.rosbridge))
        report = compare(*data)
        from importlib.metadata import version
        summary = dict(mode=report['mode'], passed=report['passed'],
                       actuator_commands_sent=0, urdf_sha256=report['urdf_sha256'],
                       official_version=version('openarm_control'),
                       case_count=len(report['cases']), fk=report['fk'],
                       failed_cases=[c for c in report['cases'] if not c['ok']],
                       note=report['note'])
        print(json.dumps(summary, indent=2, allow_nan=False))
        return 0 if report['passed'] else 1
    except Exception as error:
        print(json.dumps(dict(mode='OFFICIAL_IK_READ_ONLY', actuator_commands_sent=0,
                             passed=False, error=type(error).__name__+': '+str(error)), indent=2))
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
