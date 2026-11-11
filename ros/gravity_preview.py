#!/usr/bin/env python3
"""One-shot, READ-ONLY gravity preview for the live OpenArm 1.0 URDF.

Only application service: robot_state_publisher/GetParameters (read).
Only application subscription: JointState. No actuator command or controller
service exists here. Keep normal hardware/position controllers running.
"""
import argparse
import hashlib
import json
import math
import sys
import time

from gravity_model import GravityModel, joint_snapshot


def build_report(xml, positions, measured, age):
    model = GravityModel(xml)
    if model.root != 'world':
        raise ValueError('Expected world root: gravity orientation must be verified')
    required = ['openarm_'+arm+'_joint'+str(index)
                for arm in ('left', 'right') for index in range(1, 8)]
    for name in required:
        joint = model.joints.get(name)
        if joint is None or joint['kind'] not in ('revolute', 'continuous') or joint['mimic']:
            raise ValueError('Required independent rotary joint absent/invalid: '+name)
    torques = model.torques(positions)
    arm_masses, missing, zeros = {}, {}, {}
    for arm in ('left', 'right'):
        descendants = {model.joints['openarm_'+arm+'_joint1']['child']}
        for joint in model.order:
            if joint['parent'] in descendants:
                descendants.add(joint['child'])
        arm_masses[arm] = sum(model.links[name][0] for name in descendants)
        missing[arm] = sorted(descendants.intersection(model.missing_inertial_links))
        zeros[arm] = sorted(descendants.intersection(model.zero_mass_links))
        if arm_masses[arm] <= 0:
            raise ValueError('No positive descendant mass for '+arm)
    return dict(mode='READ_ONLY_GRAVITY_PREVIEW', gravity_enabled=False,
        controller_commands_sent=0, gravity_world_m_s2=[0., 0., -9.81],
        urdf_sha256=hashlib.sha256(xml.encode('utf-8')).hexdigest(),
        joint_state_age_s=age, arm_descendant_mass_kg=arm_masses,
        arm_links_missing_inertial=missing, arm_links_with_zero_mass=zeros,
        all_links_missing_inertial=model.missing_inertial_links,
        all_links_with_zero_mass=model.zero_mass_links,
        note='URDF dU/dq only; motor sign/torque scaling and physical masses NOT calibrated. '
             'Feedback effort validity/units depend on hardware; no hold error or motor torque inferred. '
             'Zero torque can be valid for a vertical axis. Missing inertials mean zero modeled mass. '
             'Gravity assumes the live URDF world Z axis points physically upward.',
        joints=[dict(name=name, position_rad=positions[name],
                     gravity_compensation_Nm=torques[name], measured_effort_Nm=measured.get(name))
                for name in required])


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--timeout', type=float, default=10., help='Total acquisition deadline, seconds')
    parser.add_argument('--max-age', type=float, default=.5, help='Maximum JointState ROS timestamp age')
    parser.add_argument('--description-node', default='/robot_state_publisher')
    parser.add_argument('--joint-states-topic', default='/joint_states')
    args = parser.parse_args(argv)
    if not math.isfinite(args.timeout) or not 0 < args.timeout <= 60:
        parser.error('--timeout must be finite and in (0,60] seconds')
    if not math.isfinite(args.max_age) or not 0 < args.max_age <= 1:
        parser.error('--max-age must be finite and in (0,1] seconds')
    # Deferred imports permit stdlib-only mathematical tests on non-ROS hosts.
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rcl_interfaces.msg import ParameterType
    from rcl_interfaces.srv import GetParameters
    from sensor_msgs.msg import JointState
    node = None
    rclpy.init(args=[])
    try:
        node = rclpy.create_node('openarm_gravity_readonly_preview',
                                 enable_rosout=False, start_parameter_services=False)
        deadline = time.monotonic()+args.timeout
        received = []
        # VOLATILE sensor QoS: do not accept latched historical joint feedback.
        subscription = node.create_subscription(JointState, args.joint_states_topic,
                                                lambda msg: received.append((msg, time.monotonic())),
                                                qos_profile_sensor_data)
        service = args.description_node.rstrip('/')+'/get_parameters'
        client = node.create_client(GetParameters, service)
        while not client.wait_for_service(timeout_sec=min(.1, max(0., deadline-time.monotonic()))):
            if time.monotonic() >= deadline:
                raise ValueError('Timed out waiting for read-only '+service)
        request = GetParameters.Request()
        request.names = ['robot_description']
        future = client.call_async(request)
        while not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=min(.1, max(0., deadline-time.monotonic())))
        if not future.done():
            raise ValueError('Timed out reading live robot_description')
        response = future.result()
        if response is None or len(response.values) != 1 or response.values[0].type != ParameterType.PARAMETER_STRING:
            raise ValueError('robot_description missing or not a string')
        xml = response.values[0].string_value
        model = GravityModel(xml)
        last_error = 'No fresh JointState received'
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=min(.1, max(0., deadline-time.monotonic())))
            if not received:
                continue
            message, received_at = received[-1]
            received.clear()
            try:
                if time.monotonic()-received_at > args.max_age:
                    raise ValueError('JointState receipt stale')
                stamp_ns = message.header.stamp.sec*1000000000+message.header.stamp.nanosec
                values, efforts, age = joint_snapshot(list(message.name), list(message.position),
                    list(message.effort), stamp_ns, node.get_clock().now().nanoseconds, args.max_age)
                missing = set(model.independent_joints)-set(values)
                if missing:
                    raise ValueError('JointState missing: '+', '.join(sorted(missing)))
                report = build_report(xml, values, efforts, age)
            except ValueError as exc:
                last_error = str(exc)
                continue
            report['description_service'] = service
            report['joint_states_topic'] = args.joint_states_topic
            report['joint_state_stamp_ns'] = stamp_ns
            print(json.dumps(report, indent=2, allow_nan=False))
            return 0
        raise ValueError('Acquisition deadline: '+last_error)
    except (ValueError, RuntimeError) as exc:
        print('READ_ONLY_PREVIEW_ABORT: '+str(exc), file=sys.stderr)
        return 1
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
