"""Expose per-arm dispatch telemetry from the stock Dora driver."""
import math
import time
from types import SimpleNamespace
from uuid import uuid4


# Direction probe only. The replacement motor's closed endpoint is unknown.
LEFT_OPEN = 0.
LEFT_PROBE = .06
LEFT_SPEED = .12
LEFT_FORCE = .25


def left_target(trigger):
    if not 0 <= trigger <= 1:
        raise ValueError('Invalid left trigger')
    return LEFT_OPEN + trigger * (LEFT_PROBE - LEFT_OPEN)


def configure_gripper(config, side, right_open):
    """Apply only to the workbench driver's private copy of the pedestal config."""
    name = side + '_arm'
    limits = config._config['joint_limits'][name]
    moves = config.get_start_config()['moves']
    if len(limits) != 8 or len(moves) != 1 or len(moves[0]['position'][name]) != 8:
        raise ValueError('Unsupported pedestal startup for ' + name)
    target = right_open
    if side == 'left':
        if config.get_joint_offsets(name)[7] != 0:
            raise ValueError('Verify left gripper offset before using v1 calibration')
        # The graph loads one private config per side. Only narrow existing limits.
        cfg = config._config
        if cfg.get('gripper_posforce', True) is not True:
            raise ValueError('Left J8 probe requires POS_FORCE')
        velocity = cfg.get('joint_velocity_limits')
        bounds = cfg.get('gripper_posforce_limits', [50., 1.])
        if (not velocity or len(velocity)!=8 or len(bounds)!=2 or
                not all(math.isfinite(x) and x>0 for x in [velocity[7], *bounds])):
            raise ValueError('Verify left gripper speed and force limits')
        velocity[7] = min(velocity[7], LEFT_SPEED)
        cfg['gripper_posforce_limits'] = [min(bounds[0], velocity[7]), min(bounds[1], LEFT_FORCE)]
        # Allow the measured resting position (-0.009 rad) during startup.
        low, high = limits[7]
        limits[7] = [max(low, -.02), min(high, LEFT_PROBE)]
        target = LEFT_OPEN
    low, high = limits[7]
    if not low <= target <= high or (side == 'left' and not low <= LEFT_PROBE <= high):
        raise ValueError('Gripper calibration outside configured limits for ' + name)
    for move in config.get_stop_config()['moves']:
        stop = move['position'][name][7]
        if not low <= stop <= high or (side == 'left' and stop != LEFT_OPEN):
            raise ValueError('Incompatible gripper stop position for ' + name)
    moves[0]['position'][name][7] = target


def install_alignment(official):
    original = official._align

    def align(arm, state, new_position, name, threshold, trigger=None):
        # RealArm validates the trigger gesture first. Only align at neutral.
        if name == 'left_arm' and trigger == 'gripper':
            if new_position[-1] != LEFT_OPEN:
                return False
        return original(arm, state, new_position, name, threshold, trigger=trigger)

    official._align = align


def install_telemetry(official, arrow):
    driver = official.openarm_driver
    original_state_output = official.build_state_output

    class ObservedDriver(driver.SingleArmDriver):
        def __init__(self, *args, **kwargs):
            self.capture_driver = uuid4().hex
            self.capture_dispatched = False
            super().__init__(*args, **kwargs)

        def socket_writes(self):
            try:
                return self.openarm.get_bus_status().writes_ok
            except (AttributeError, RuntimeError, OSError):
                return None

        def send_position(self, position):
            before = self.socket_writes()
            sent = super().send_position(position)
            after = self.socket_writes()
            self.capture_dispatched = (sent is True and before is not None and after is not None
                                       and after - before == 8)
            return sent

        def fetch_state(self, *args, **kwargs):
            state = super().fetch_state(*args, **kwargs)
            dispatched = (getattr(self, 'last_command_dispatch_timestamp_ns', None)
                          if self.capture_dispatched and not getattr(self, 'safety_stop_reason', None) else None)
            target = getattr(self, 'last_command', None)
            return dict(state, capture_driver=self.capture_driver, capture_dispatch_ns=dispatched,
                        capture_target=list(target) if dispatched and target is not None else None,
                        capture_state_ns=self.motor_observed_at() if dispatched else None)

        def motor_observed_at(self):
            try:
                now = time.time_ns()
                ages = [self._health_collections[collection].get_link_stats(index).seconds_since_response()
                        for _, collection, index in self._health_axes]
                if len(ages) == 8 and all(math.isfinite(age) and 0 <= age <= .15 for age in ages):
                    # Retain the age of the oldest axis in the aggregate qpos snapshot.
                    return now - round(max(ages) * 1e9)
            except (AttributeError, IndexError, OSError, RuntimeError, TypeError):
                pass
            return None

    def state_output(state, health):
        original = original_state_output(state, health)
        fields = list(original.type)
        arrays = [original.field(index) for index in range(len(fields))]
        for name, kind in (('capture_driver', arrow.string()), ('capture_dispatch_ns', arrow.int64()),
                           ('capture_state_ns', arrow.int64()),
                           ('capture_target', arrow.list_(arrow.float32()))):
            arrays.append(arrow.array([state.get(name)], type=kind))
            fields.append(arrow.field(name, kind))
        return arrow.StructArray.from_arrays(arrays, fields=fields)

    official.openarm_driver = SimpleNamespace(Config=driver.Config, SingleArmDriver=ObservedDriver)
    official.build_state_output = state_output


if __name__ == '__main__':
    from dora_openarm import main as official
    import pyarrow as pa

    install_telemetry(official, pa)
    install_alignment(official)
    official.main()
