# OpenArm 实机启动与使用

更新日期：2026-10-22。当前状态：用户已确认机械臂可以正常使用。

## 1. 现在使用的是什么程序

当前方案是 **原始 OpenArm 硬件驱动覆盖层 + 官方 MoveIt/RViz 实机 demo**。

启动入口是官方 ROS 2 launch 文件：

```text
openarm_bimanual_moveit_config/demo.launch.py
```

控制链路如下：

```text
RViz 选择目标
  -> MoveIt 规划和执行
  -> joint_trajectory_controller
  -> ros2_control / openarm_hardware
  -> CAN-FD
  -> 真实机械臂

真实关节反馈 -> /joint_states -> MoveIt 和 RViz
```

RViz 是操作界面，MoveIt 负责规划，硬件驱动负责实际收发电机命令。

此前 `~/ros2_ws` 中的硬件驱动被试验方案修改过。因此，现在用独立目录 `~/openarm-official-compare` 中恢复的原始驱动覆盖它。这里的“原始驱动”来自之前保留的 `original.cpp`、`original.hpp`，未另行确认其对应的上游提交版本。

**后续以当前已跑通的覆盖层为基准，不再混用旧的自定义试验驱动。**

## 2. 当前环境

| 项目 | 当前值 |
| --- | --- |
| Ubuntu 用户 | `wuya` |
| ROS 版本 | ROS 2 Humble |
| 主工作空间 | `~/ros2_ws` |
| 原始硬件驱动覆盖层 | `~/openarm-official-compare` |
| 机械臂型号 | OpenArm v1.0 |
| 左臂接口 | `can0` |
| 右臂接口 | `can1` |
| CAN 配置 | CAN-FD，仲裁速率 1 Mbps，数据速率 5 Mbps |
| ROS 通信域 | `ROS_DOMAIN_ID=42` |
| ROS 本机通信 | `ROS_LOCALHOST_ONLY=1` |

**启动行为：原始驱动在激活时自动使能并执行回零。此 demo 会启动双臂和夹爪，并非只启动左臂。** 启动前需要为两臂及夹爪留出活动空间；RViz 中选择 `left_arm` 只决定后续规划的机械臂，不会改变启动范围。

## 3. 日常启动

以下命令均在 Ubuntu 终端执行。覆盖层已经编译好时，无需每次重新编译。

### 第一步：供电和 CAN

确认机械臂已供电，两个 USB-CAN 设备已连接到 Ubuntu 虚拟机。先结束旧 demo、旧试验及其他会向电机发命令的程序；保持同一时间只有一套硬件控制程序。

只读查看 CAN 状态：

```bash
ip -details -statistics link show type can
```

应看到 `can0` 和 `can1` 均为 `UP`、`ERROR-ACTIVE`，启用 `FD`，`bitrate 1000000`、`dbitrate 5000000`、`qlen 100`。

如果接口尚未配置，在硬件控制程序停止后执行：

```bash
sudo -v
for task_can in can0 can1; do
  sudo ip link set "$task_can" down || break
  sudo ip link set "$task_can" type can bitrate 1000000 dbitrate 5000000 fd on || break
  sudo ip link set "$task_can" txqueuelen 100 || break
  sudo ip link set "$task_can" up || break
done
ip -details -statistics link show type can
```

任何一步报错时先解决报错，不继续启动 demo。配置接口成功本身不代表已收到电机反馈。

### 第二步：按固定顺序加载环境

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
source ~/openarm-official-compare/install/local_setup.bash
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=1
ros2 pkg prefix openarm_hardware
```

最后一条的预期输出：

```text
/home/wuya/openarm-official-compare/install/openarm_hardware
```

**如果输出是 `~/ros2_ws/install/...`，先重新按上述顺序加载环境。** 最后加载的覆盖层决定使用哪套驱动；加载覆盖层后不要再次加载 `~/ros2_ws/install/setup.bash`。

### 第三步：启动官方实机 demo

在同一个终端执行，并保持终端运行：

```bash
ros2 launch openarm_bimanual_moveit_config demo.launch.py \
  arm_type:=openarm_v1.0 \
  use_fake_hardware:=false \
  left_can_interface:=can0 \
  right_can_interface:=can1 \
  can_fd:=true \
  robot_controller:=joint_trajectory_controller
```

这里明确指定 v1.0 和左右 CAN 映射，因为官方 launch 的默认型号、接口映射与当前设备不同。`use_fake_hardware:=false` 表示控制真实机械臂。

## 4. 在 RViz 中控制左臂

1. 等待驱动初始化、回零和控制器加载完成，确认 RViz 的当前模型随真实关节状态更新。
2. 在 `MotionPlanning` 面板将 `Planning Group` 设为 `left_arm`。
3. 将 `Start State` 设为当前状态 `<current>`。
4. 首次操作将速度和加速度缩放值均设为 `0.05`，后续根据实际效果调整。
5. 拖动末端交互标记设置目标，点击 `Plan` 查看规划轨迹。
6. 确认轨迹和周围空间合适后点击 `Execute`，真实左臂会执行轨迹。

`Plan` 只规划和预览；`Execute` 才执行。需要机械臂前伸时，通过末端目标规划，让 MoveIt 计算各关节配合运动。

## 5. 运行状态检查

需要排查时另开终端，先执行第 3 节“第二步”的环境加载，再运行以下只读命令：

```bash
ros2 control list_controllers
ros2 control list_hardware_components
ros2 topic info /joint_states --verbose
timeout 8s ros2 topic echo /joint_states --once
ros2 action list -t
```

重点确认：

- `joint_state_broadcaster` 和左右 `joint_trajectory_controller` 为 `active`。
- `/joint_states` 有持续、时间戳更新的真实关节反馈。
- 存在 `/left_joint_trajectory_controller/follow_joint_trajectory` 和右臂对应 action。

之前出现的 `explicit per-arm trial opt-in required` 表示误加载了旧自定义驱动，应检查覆盖层路径。它曾导致 `ros2_control_node` 退出，继而造成控制器服务不可用、MoveIt 无法获取当前状态。遇到这类现象先看驱动是否启动成功，不能仅凭 MoveIt 提示就认定是时钟问题。

## 6. 停止与再次启动

先让当前运动结束，再在启动 demo 的终端按 `Ctrl+C`，等待进程退出。原始驱动的 `on_deactivate` 实现会发送失能命令，但终端退出本身不等于已核验电机失能；需要断电时先支撑机械臂，避免失去保持力后下落。

再次启动时沿用第 3 节顺序，不同时启动第二套 demo。

## 7. 哪些旧程序不再用于当前实机启动

- 不再使用 `~/openarm-real-startup/run-arms-trial.sh` 发起运动。
- 不再使用旧 `start-arm-trial.sh` 或 `patch_startup.py` 替换当前驱动。
- 不需要旧试验方案的 `OPENARM_REAL_ENABLE` 使能令牌。
- 不使用 `openarm-can-demo` 代替当前整机 MoveIt 控制链路。

Windows 项目中的旧工具、ZIP、实施计划和推理记录已移至 [归档目录](../_archive/2026-10-22-obsolete-arm-trials/README.md)，不再放在当前 `tools/` 和网站下载目录中。原始驱动备份保留于归档内的 `tools/real-startup/fixtures/original.cpp`、`original.hpp`。此次整理未移动 Ubuntu 上的文件。

此前自定义方案只有抽动、无法完成轨迹，其内部具体原因未最终确认；现在的可用基准是用户已确认正常的原始驱动方案。

## 8. 覆盖层维护说明

仅在这个覆盖层的源码确实需要重新编译时执行，日常启动跳过：

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
cd ~/openarm-official-compare
colcon build --packages-select openarm_hardware --executor sequential --event-handlers console_direct+
```

编译成功后新开终端，按第 3 节加载环境并启动。不要为了接入网页修改当前已跑通的硬件驱动。

## 9. 网页接入现状

保留当前官方驱动和 MoveIt 链路，把网页作为另一种操作界面；下面几项都已实现，官方驱动本身没有修改：

1. 接收真实 `/joint_states`，在网页展示实机姿态与连接状态。
2. 网页提交目标，由 ROS 侧调用官方 MoveIt 规划并返回预览。
3. 网页确认执行后，通过现有轨迹控制器执行，回传进度、完成、取消和错误状态。
4. 方向按钮的连续调整使用本地逆解与整臂虚影，不发送运动；连续点动仍走 MoveIt Servo 入口，不把网页消息直接转换成 CAN 电机命令。
5. 上下电按官方驱动的生命周期语义实现：下电先记录位置、受控回零再断电，上电通电回零后回到记录位置，详见下段与 [网页 ROS 接入说明](ros/README.md)。

旧网页协调服务 `start-coordinator.sh` 仍为 mock 专用。实机入口 `start-real.sh` 支持左右臂相同的关节/XYZ 目标规划、预览、执行、取消和真实关节显示。笛卡尔方向按钮短按立即更新整臂蓝色虚影，长按连续调整，网页使用官方 URDF 副本同步求解几何逆解，不等待网络 IK；实色模型始终显示实机反馈。不可达时虚影与目标点一起保留最后有效姿态。松开不规划、不运动；点击“规划虚影位置”，将已求解的完整七关节目标交给官方 MoveIt 规划和检查碰撞，再点击上方“执行已规划路径”。即时虚影不做碰撞检查。下方绝对 XYZ 输入、目标点和橙色路径虚影独立，不覆盖蓝色草稿，只能在下方执行；一次保留一条可执行路径。该更新只需刷新网页，不重启驱动、不需要 Servo 或额外 IK 安装。局部逆解保持末端朝向；路径限制关节姿态邻域、检查终点和路径转角，不强制全程朝向固定。不可达或不合理的路径不能执行。目标调整速度与实机规划速度分开设置。“双臂归位”按官方 SRDF 的 `home` 依次规划执行左、右臂。网页上下电已实现，两次都是真实运动：下电先停轨迹、记录当前位置，再受控回到零位、停用控制器并给该臂断电；上电先给该臂通电（官方驱动的激活流程同时使能和回零），等零位静止后恢复控制器，再自动回到下电前记录的位置——没有记录时停在零位，另一臂处于断电状态时回位照常执行，但会在确认框、状态行和操作记录里警示碰撞检查不可靠；断电只拒绝那一臂，另一臂仍可规划、执行与点动。零位判据只看该臂七个关节。下电前需要确认，文案提示断电后该臂立即失去保持力矩、可能在重力下掉落，请先托住/支撑；网页上没有支撑勾选框，断电后该臂可以手动推动。是否可用以按钮状态为准。命令行逃生通道 `/openarm_web/{left,right}_force_disable` 跳过归零、停控制器并直接断电，也是唯一能清除故障锁存的路径，网页上没有对应按钮。部署与更新步骤见 [网页 ROS 接入说明](ros/README.md)，不会修改当前硬件驱动。

跨 Windows/Ubuntu 使用绑定网络地址的 rosbridge；ROS 节点仍保持 `ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=1`。新增 Web 实机链路的规划、执行与点动已于 2026-10-23 在实机验证：连接官方 demo 后，笛卡尔点动 Z+ 预览 → 规划 → 执行成功，左臂 TCP 的 Z 由 76.0 mm 变为 96.3 mm。本次新增的上下电流程只做了离线测试，仍需在 Ubuntu 部署后核实，不能将本地测试等同于真实机械臂运动验证。

此前连续 Servo 点动若遗留“停止结果待核实”故障，需先核实机械臂静止，再按 [实机停止确认更新步骤](ros/README.md#实机点动停止确认修复与更新) 更新并重启网页协调服务。当前目标调整不再发送 Servo 点动命令；更换页面不能自行清除 Ubuntu 上已有的故障锁。
