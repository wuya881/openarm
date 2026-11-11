# 官方位置 IK 接入（OpenArm 1.0 / Humble / Quest）

22项只读数值测试已在 Ubuntu openarm_control 0.4.0 通过。新模式复用同一库，
由独立 Python 3.12 子进程计算位置，ROS 3.10 继续负责原位置控制器。
未启用Dora默认V2电机驱动、未改CAN映射、未提高速度或重力比例。

## 更新和启动（原实机驱动、rosbridge、Servo保持运行）

先在 Quest 按 B / 退出实机跟随。只在终端4按 Ctrl+C 停止网页协调器，
确认实机仍保持；将 Windows 新的同名 openarm-web-ros.zip 复制覆盖到 Ubuntu 家目录。

终端4：
```bash
python3 -m zipfile -e ~/openarm-web-ros.zip ~/openarm-web-ros
bash ~/openarm-web-ros/start-real.sh --official-ik
```
应看到 `VR backend: official-position` 和 `VR_COLLISION_EXECUTOR=dedicated`。
启动不发送机械臂目标，不启用/关闭原硬件。终端5仍为
`bash ~/openarm-web-ros/start-servo.sh --real`，终端6仍为
`bash ~/openarm-web-ros/start-official-webxr.sh --real`。
没有改这些服务时不要重复启动同一份。

Quest 关闭旧标签，重新打开：
`https://192.168.137.1:8444/?v=official-position1`
Start进入，确认模型反馈同步，关闭系统菜单，两手先松开，左X启用。
终端4应出现 `VR_BACKEND=official-position-ik-v1 openarm_control=0.4.0`。
首次会导入/预热官方库；如果启动超时会停止，不能当作启用成功。

首轮只握左手，保持不动3秒（不应自行改变举手目标），再缓慢上移手柄
约2厘米，实机目标约4毫米；松手应保持，B停止。保持右手松开。
先验证上述动作，再分别检查右臂及双臂。当前限速5mm/s、0.05rad/s，
不是视频中的高速档。没有通过现场验收前，不扩大范围和速度。

## 接管和故障行为

- 手柄锚点由当前控制器目标的 FK 定义；实测姿态用于跟踪、工作区和碰撞。
- 官方 IK 每次从最后接受的位置参考同步，拒绝的解不累计进下一轮。
- 目标推进保留0.015rad软跟踪预算，0.02rad原硬停止不变；落后时暂停向外推进。
- 只向握持臂发布七轴位置；松手不改另一臂或夹爪。原 Servo 仅收零输入，
  保留碰撞监控，旧缓存轨迹不再作为位置目标。
- 同样保留组合碰撞、反馈新鲜度、XR租约和空间变化、重力稳定比例约束。
- 故障只停止转发、暂停项目私有 Servo 并核验静止，不停原控制器或断电。
- 重力会话与本次更新独立：这里没有重新编译插件、增大比例或声称物理补偿已校准。

## 回退

退出跟随，在终端4 Ctrl+C 后运行 `bash ~/openarm-web-ros/start-real.sh` 即用原模式。
无自动故障回退；需操作者显式重新启用。完整改前备份保留于 Windows
`E:\shigongzuo\first\_archive\2026-11-05-official-position-before`。

若官方环境路径不同，启动前设
`export OPENARM_OFFICIAL_IK_PYTHON=/实际目录/.venv/bin/python`。
仅支持已验证库版本0.4.0/0.5.0。错误请发终端4最后几行和终端6停止原因，
不要同时启动另一个CAN驱动。
