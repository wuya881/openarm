"""Offline wrist handover check using the OpenArm 1.0 model and official IK."""
import argparse
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from scipy.spatial.transform import Rotation
from openarm_control import ArmSetup, IKParams, Kinematics

from official_ik import build_calculation_model


def rotation(pose):
    return Rotation.from_quat(pose[[4, 5, 6, 3]])


def make_pose(position, orientation):
    return np.r_[position, orientation.as_quat()[[3, 0, 1, 2]]]


def anchored_pose(tool_start, hand_start, hand_now):
    delta_rotation = rotation(hand_now) * rotation(hand_start).inv()
    position = tool_start[:3] + (hand_now[:3] - hand_start[:3])
    return make_pose(position, delta_rotation * rotation(tool_start))


def pose_error(target, reached):
    return {
        'position_mm': float(1000 * np.linalg.norm(reached[:3] - target[:3])),
        'rotation_deg': float(np.rad2deg((rotation(target).inv() * rotation(reached)).magnitude())),
    }


def wrist_cases(tool_start, sides):
    for side_index, side in enumerate(sides):
        tool = tool_start[side_index]
        hand = make_pose([.25, -.15 if side == 'right' else .15, -.20],
                         Rotation.from_euler('z', 15, degrees=True) * rotation(tool))
        yield side_index, 'stationary-trigger', anchored_pose(tool, hand, hand), tool
        for index, axis in enumerate('xyz'):
            for sign in (-1, 1):
                turn = Rotation.from_euler(axis, sign * 10, degrees=True)
                rotated = make_pose(hand[:3], turn * rotation(hand))
                expected = make_pose(tool[:3], turn * rotation(tool))
                yield side_index, f'{axis}-rotation-{sign:+d}', anchored_pose(tool, hand, rotated), expected
                delta = np.zeros(3)
                delta[index] = sign * .005
                moved = make_pose(hand[:3] + delta, rotation(hand))
                expected = make_pose(tool[:3] + delta, rotation(tool))
                yield side_index, f'{axis}-translation-{sign:+d}', anchored_pose(tool, hand, moved), expected


def run(model_path):
    sides = ('right', 'left')
    setup = ArmSetup.from_args(str(model_path), 'bimanual',
                               'right_ee_control_point', 'site', 'left_ee_control_point', 'site',
                               keyframe=None, origin_frame='world')
    seed = np.deg2rad([0., 0., 0., 90., 0., 0., 0., 0.])
    seed_pair = np.tile(seed, 2)
    kin = Kinematics(setup, IKParams(dt=.02, max_iters=5, nullspace_cost=0.))
    start = kin.fk_bimanual(seed, seed)
    results = []
    for side_index, name, target, expected in wrist_cases(start, sides):
        kin.sync(seed_pair)
        targets = list(start)
        targets[side_index] = target
        for _ in range(45):
            for side, pose in zip(sides, targets):
                kin.set_target(side, pose)
            solution = kin.solve()
            if solution is None or solution.shape != (16,) or not np.isfinite(solution).all():
                raise RuntimeError('IK returned no finite bimanual solution for ' + name)
        reached = kin.fk_bimanual(solution[:8], solution[8:])
        error = pose_error(expected, reached[side_index])
        inactive = pose_error(start[1 - side_index], reached[1 - side_index])
        joint_change_deg = float(np.rad2deg(max(abs(solution - seed_pair))))
        stationary_ok = name != 'stationary-trigger' or joint_change_deg < .01
        passed = (error['position_mm'] < .5 and error['rotation_deg'] < .5 and
                  inactive['position_mm'] < .5 and inactive['rotation_deg'] < .5 and stationary_ok)
        results.append(dict(side=sides[side_index], case=name, passed=passed, **error,
                            max_joint_change_deg=joint_change_deg))
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--urdf', type=Path, default=Path(__file__).with_name('simulation_v1.urdf'))
    args = parser.parse_args()
    urdf = args.urdf.read_text(encoding='utf8')
    with TemporaryDirectory(prefix='openarm-wrist-probe-') as directory:
        model = Path(directory) / 'openarm_v1.xml'
        build_calculation_model(urdf, model, dora_v1_tool_frame=True)
        results = run(model)
    passed = all(result['passed'] for result in results)
    report = dict(mode='WRIST_ALIGNMENT_OFFLINE', actuator_commands_sent=0, passed=passed,
                  case_count=len(results), max_position_error_mm=max(row['position_mm'] for row in results),
                  max_rotation_error_deg=max(row['rotation_deg'] for row in results),
                  stationary=[row for row in results if row['case'] == 'stationary-trigger'],
                  failures=[row for row in results if not row['passed']])
    print(json.dumps(report, indent=2, allow_nan=False))
    return 0 if passed else 1


if __name__ == '__main__':
    raise SystemExit(main())
