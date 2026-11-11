"""Read the final Dora startup pose for the OpenArm 1.0 display and simulator."""
import math
import os

from coordinator_core import joint_names


def load_start_pose():
    from openarm_driver.config import Config

    config = os.getenv('OPENARM_DORA_CONFIG') or 'openarm_pedestal'
    moves = Config(config).get_start_config()['moves']
    if not moves:
        raise ValueError('Dora config has no startup moves: ' + config)
    target = moves[-1]['position']
    pose = {}
    for side in ('left', 'right'):
        joints = target[side + '_arm'][:7]
        if len(joints) != 7 or not all(math.isfinite(value) for value in joints):
            raise ValueError('Invalid Dora startup joint values for ' + side)
        # The v1 finger uses metres; keep the existing closed virtual gripper.
        pose.update(zip(joint_names(side), [float(value) for value in joints] + [0.0]))
    return pose
