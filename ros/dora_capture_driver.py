"""Expose right-arm dispatch telemetry from the stock Dora driver."""
import math
import time
from types import SimpleNamespace
from uuid import uuid4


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
    official.main()
