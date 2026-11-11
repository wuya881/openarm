# Private Humble Servo runtime

This standalone executable uses the installed MoveIt **2.5.10** public libraries.
It preserves the stock Trigger services, joint/scene/world monitors and Servo
collision checking. It does not start the maintained-scene publisher whose first
serialization appears in the reported crash. No system ROS files are patched.
The initial `/get_planning_scene` request must succeed; Servo starts only through
the coordinator's explicit `~/start_servo` request. Output must remain on the
node's private `/trajectory` topic and collision checking must remain enabled.

Build only, from the existing validated Humble environment (these commands do
not launch a node or call a robot service):

```bash
bash ~/openarm-web-ros/build-servo-runtime.sh
```

The builder configures CMake and compiles with one job, then records the source
signature required by the launcher. Direct CMake commands alone do not create
that deployment stamp. Source updates require rebuilding; no stock fallback.

The binary is `.servo-runtime-build/openarm_web_servo_node`. Existing launcher
arguments, including `--ros-args -r __node:=openarm_web_servo_left`, parameter
files and scene topic remappings, apply directly. The launcher owns deployment.
No `cmake --install` or replacement of `/opt/ros` is needed.

Local protocol check:

```bash
python3 -B servo_runtime/test_protocol.py -v
```

That check compiles the wrapper against temporary boundary fakes and exercises
the four service callbacks, initialization order and rejected configurations.
It does **not** verify installed ROS headers, ABI, live collision behavior or
the Ubuntu build; those need the real Ubuntu environment.

Startup adaptation and license sources:

- [MoveIt 2.5.10 Servo node](https://github.com/moveit/moveit2/blob/2.5.10/moveit_ros/moveit_servo/src/servo_node.cpp)
- [Stock executable](https://github.com/moveit/moveit2/blob/2.5.10/moveit_ros/moveit_servo/src/servo_node_main.cpp)
- [Exported CMake targets](https://github.com/moveit/moveit2/blob/2.5.10/moveit_ros/moveit_servo/CMakeLists.txt)

The adapted source retains the upstream BSD 3-Clause notices.
