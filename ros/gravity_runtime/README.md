# Effort-only gravity commissioning controller

Package `openarm_web_gravity`, plugin `openarm_web_gravity/GravityController`.
Humble parameters `model_path` and `expected_model_hash` are both required. The
second must equal the export's exact expanded-URDF SHA256. Only fourteen
`openarm_{left,right}_joint{1..7}/effort` command interfaces are claimed. All
available states are shared; required positions are bound by exact exported name,
including the two independent finger coordinates when present in the model.

Activation writes zero. A **new source timestamp and new steady receipt after
activation** are required for the first heartbeat and joint sample. The session
must allow joint feedback to arrive before sending its first scale heartbeat.
No heartbeat keeps an initially valid controller idle at zero. Once a heartbeat
is accepted, lost, replayed, invalid or stale input latches a fault. ROS source
age and steady receipt age must each be at most 250 ms. All exported coordinate
limits are validated and checked against state and JointState values. JointState
and claimed state positions must agree within 0.05 coordinate units.

`~/scale` is WrenchStamped: stamp strictly increases, frame_id is the raw model
hash, force.x is scale [0, 0.25], every other field is zero. Scale starts at zero
and slews at 0.25/s. Joints 1-4 have a 2 Nm cap and 1 Nm/s slew; joints 5-7 have a
0.5 Nm cap and 0.25 Nm/s slew. These are commissioning bounds, not motor ratings.
Faults ramp the already applied torque toward zero, remain latched, and return
OK from update so existing position controllers continue. Normal sessions wait
until torque **and applied scale** are exactly zero before deactivating. External
deactivation immediately zeros effort, resets the runtime and succeeds because
Humble controller_manager releases interfaces even if deactivation fails. Late
updates and incomplete/released interface maps are guarded before every access.
Explicit idle checks and the zero wait remain necessary before unload/restart; this
controller never switches another controller or powers hardware down.

`~/status` at up to 10 Hz is Float64MultiArray. The first dimension label is the
raw model hash; twenty values are ROS stamp, persistent sequence, health
(0 idle, 1 ramping, 2 settled active, 3 fault), applied scale, target scale,
maximum absolute torque, and fourteen torques in exported effort order. Health 2
requires scalar and every torque to have reached the requested target.

The model uses SI world-Z gravity and the URDF coordinate signs. OpenArmX is an
architectural reference under CC-BY-NC-SA; this native model/controller are
independently implemented, without copied source, torque signs or motor mapping.
The actual hardware driver's MIT write already includes effort feedforward;
no driver modification is part of this package. Commissioning must physically
verify each sign at low scale before increasing.

Portable safety verification (from this directory):

```sh
g++ -std=c++17 -Wall -Wextra -Werror -I include tests/test_safety.cpp -o /tmp/gravity-safety
/tmp/gravity-safety
```

The portable safety/model tests do not establish ROS ABI compatibility, plugin
discovery, live timestamp behavior, actuator signs or physical calibration.
Ubuntu Humble compilation and idle lifecycle tests must precede physical torque
commissioning. Plugin discovery requires deliberate driver restart into the
installed overlay; build/export do not restart the running driver.
