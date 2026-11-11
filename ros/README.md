# Ubuntu 网页协调服务

## 当前优先：工作台控制 1.0 虚拟模型

用户要求先跑通模型，再接实机。更新同名包后，在终端6使用
`bash ~/openarm-web-ros/start-official-webxr.sh --sim`，打开原工作台
`https://192.168.137.1:8444/real-preview/?v=sim1`，点“进入 VR 仿真”。
此模式不连接ROS或CAN，也不需要实机服务。完整步骤见 [SIMULATION_DEPLOY.md](SIMULATION_DEPLOY.md)。
下面的实机章节属于后续验收，不能用仿真成功代替物理验证。

## 2026-11-05 官方位置 IK 模式

Ubuntu官方0.4.0在真实1.0模型22项只读验证通过后，新增
`bash ~/openarm-web-ros/start-real.sh --official-ik`。
此模式用官方库直接计算绝对关节位置，保留现有JTC保持参考；不再把Servo速度
叠加成参考。Private Servo仅收零输入用于碰撞监控，旧输出不接入运动。
默认无参数仍是原模式，故障不会自动切回。部署、现场验证和回退见
[OFFICIAL_IK_DEPLOY.md](OFFICIAL_IK_DEPLOY.md)。本地数值和回归通过不代表实机已验收。

## 2026-11-04 启动环境和 MoveIt 2.5.10 场景发布崩溃适配

如果重复加载环境后提示Wrong hardware overlay，而实际实机进程加载的是openarm-official-compare驱动，本版ros_environment.sh会在新适配进程内重建已知ROS路径顺序；保留其他SDK路径，不修改正在运行的驱动或系统配置。start-real/start-servo都复用它，硬件来源核验仍保留，没有绕过检查。

用户本次Servo在scenePublishingThread→getPlanningSceneMsg→getPadding→std::_Rb_tree_increment段错误退出。核对2.5.10源码发现启动先开场景发布、随后请求主场景，首次序列化缺场景锁，与日志匹配但现场根因尚未证实。本版仅在项目内增加私有Servo可执行文件，连接现有2.5.10库，保留场景/关节读取、初始场景请求、四个Trigger服务及Servo自带碰撞检查，不再开未使用的maintained-scene发布线程。没有关闭碰撞或改系统MoveIt。

更新同名ZIP并解压后，首次需要在Ubuntu编译（原demo/rosbridge继续运行）：

```bash
bash ~/openarm-web-ros/build-servo-runtime.sh
```

看到PRIVATE_SERVO_BUILD_OK表示编译完成；构建本身不启动节点或发运动。再运行`bash ~/openarm-web-ros/start-servo.sh --real`，左右应出现`Private Servo ready; maintained-scene publication disabled; awaiting start service`并保持运行。未编译、没有执行权限或源码签名变化时拒绝启动，不回退原入口。构建在项目`.servo-runtime-build`内，不执行cmake install。

Windows仅验证了临时C++/CMake边界替身，实际ROS头文件编译、碰撞反馈及避开崩溃效果仍需Ubuntu验收。若编译失败，保留完整错误，不改控制器/CAN/电源、不关闭碰撞。No 3D sensor plugin提示本身不代表这个段错误，也不应据此关碰撞。回退使用_archive/2026-11-04-servo-startup-before中的改前ZIP；不要直接拿旧段错误入口继续实机跟随。

## 2026-11-04 保持参考交接、VR模型及重力只读预览

本版修正零速度Servo输出等于实测角度、覆盖原MIT保持目标的问题。VR启用先读取两臂当前JTC reference/desired与actual/feedback，要求新鲜、连续静止和动作空闲；保留原保持参考，再按经过原保护校验的Servo速度叠加小增量。实际发给位置控制器的是t=0保持参考和t=20ms目标两个位置点，不从下沉实测角度重新插值。未握持的臂不发新轨迹；松手/退出仍保持已接受目标，不断电。不是重力前馈，也不修改kp/kd或给关节统一加固定角度。

状态`vr.reference_policy=preserve-controller-reference-v1`用于识别本版；官方XR与工作台均拒绝用旧后端启用跟随。首次握持先用零输入排空旧Servo输出，后续才接收新运动输出。所有原始Servo限速/关节限位、签名跟踪误差变化、外部JTC动作/参考、控制器超时配置、组合碰撞与挑战/追踪/心跳仍校验；异常只停止转发并暂停私有Servo，不停硬件控制器或断电。零位可能奇异，真正跟随前仍须用RViz逐臂规划并确认hands_up。

官方XR根页面增加本地v1网格显示，使用实测`/joint_states`更新；无数据、过期或缺关节时灰色并提示。预置模型版本尚未与运行时URDF自动比对，页面明确标识；放在头显前方用于预览，没有做现实空间叠合标定。全部JS/几何来自本地，无新增CDN依赖。模型出处/许可证见`MODEL_LICENSE.txt`。

保持原demo与rosbridge运行，停止旧协调器/私有Servo/XR后更新同名ZIP：

```bash
python3 -m zipfile -e ~/openarm-web-ros.zip ~/openarm-web-ros
bash ~/openarm-web-ros/start-real.sh
```

另开终端5运行`bash ~/openarm-web-ros/start-servo.sh --real`，终端6运行`bash ~/openarm-web-ros/start-official-webxr.sh --preview`；Quest打开`https://192.168.137.1:8444/`。截图操作工作台仍在`https://192.168.137.1:8444/real-preview/`，它有自己的WebXR模型和同一ROS租约入口；一次只使用一个VR控制入口。更新后的Windows工作台将模型锚定在首次有效头显视线前方。

**重力预览不是启用补偿。** 实际驱动已由用户确认14个effort指令接口可用且未占用；需继续核对真实URDF质量、力矩方向/比例和输出故障处理，不能直接套OpenArmX的Robstride方向、CAN参数或20/7/2Nm限幅。本包的`gravity_preview.py`只有GetParameters读取和JointState订阅，无力矩或轨迹发布接口：

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=1
python3 ~/openarm-web-ros/gravity_preview.py --timeout 10 --max-age 0.5
```

输出`READ_ONLY_GRAVITY_PREVIEW`、`gravity_enabled:false`、`controller_commands_sent:0`及14关节Nm，是计算核对结果；不代表已开启电机重力补偿。计算使用实际world完整URDF、固定工具及mimic，包含质量缺失诊断；电机符号和物理质量未标定。反馈丢失/超时则报错退出。

OpenArmX APK→UDP→ROS可以作为后续输入适配，网页仍负责模型、状态与会话；在Quest运行原生APK时，电脑工作台可显示状态，不等于同时在头显浏览器运行WebXR。当前运行包仍使用WebXR输入；尚未迁移APK闭源IK/forward_position_controller，也未启用重力补偿。参考源码单独存放，不覆盖现有OpenArmHW/CAN-FD配置。回退使用改前同名ZIP，先退出本版XR/协调器/私有Servo，保留原驱动。

## 2026-11-03 WebXR 双臂实机适配（待现场验收）

新增 `vr_core.py`、`vr_kinematics.py`、`vr_servo.py`。原驱动、CAN、标零和电源流程保持现状。VR会话与原规划/点动共用运动锁，默认没有活动会话。Windows侧同一8444网址下的`/real-preview/`提供操作台、实机反馈和明确的VR预览/实机跟随入口。原型页面已升级完整1.0模型，但动作执行仍需现场验证。

默认平移比例0.2、握持目标偏移最大50mm、姿态偏移最大30度，线速度最大5mm/s、角速度最大0.05rad/s、既有关节限速0.3rad/s。首次启用后必须先释放握持键，再握持对齐当前TCP。松手丢弃旧输出，重新握持重新对齐；退出、菜单遮挡、参考空间reset、追踪/反馈丢失、250ms命令过期都会请求双臂停止。启动不会回零或切换硬件；夹爪仍由原接口控制，本轮VR不映射扳机到夹爪。

服务为`/openarm_web/vr_start`、`/openarm_web/vr_stop`（Trigger），输入`/openarm_web/vr_command`（String）。原状态服务增加`vr`字段。不要从CLI或自动化测试调用真实`vr_start`来验证安装；只读查询`get_status`即可。窗口显示“已请求停止”代表请求已发出，只有状态回到`stopped`才是暂停及连续静止核验完成；fault保留运动锁，不自动断电或关闭硬件控制器。停止按钮、原jog_stop和下电接管入口均通知VR。

部署时先停止已有运动并确认静止，只在协调服务终端Ctrl+C，保留官方demo/驱动、rosbridge和两臂Servo终端。把同名`openarm-web-ros.zip`复制到Ubuntu主文件夹，然后执行：

```bash
python3 -m zipfile -e ~/openarm-web-ros.zip ~/openarm-web-ros
bash ~/openarm-web-ros/start-real.sh
```

头显退出旧页面后重新打开`https://192.168.137.1:8444/real-preview/`。先用VR预览核对左右与方向，再由操作者明确进入实机跟随，按左臂小幅、右臂小幅、双臂小幅以及松手/退出停止的顺序验收。请保留急停能力和周围净空。

组合碰撞检查仍是离散检查，采样左右各0/0.5/1进度的9种组合并保留Servo在线检查。检查后实测起点变化超过关节0.001rad或夹爪0.0001m则废弃候选。它不构成连续碰撞证明或未知环境的避障承诺。硬件端尚未部署和物理试动，不将自动化测试当作现场验收。

后续规划为头部/左腕/右腕相机、时间对齐的图像/实际关节/已校验动作记录、OpenArmDataset→LeRobot格式、分水果示教策略训练与受控实机推理。相机尚未接入，没有水果数据集或训练完成的模型。

## 2026-10-31：夹爪执行成功后核对实际到位

现场出现控制器desired/output约43.91mm、actual约0.65mm，偏差约43.26mm却返回执行完成。新版协调器在任一夹爪执行通路返回成功后，再等待最多2秒读取新鲜实际位置，距本次轨迹末点不超过1mm才向网页返回成功。反馈过期、未到位或控制状态变化则返回失败并记录关节名、目标/实际/偏差；取消仍返回取消。不会自动重试、重新使能、切换控制器或失能，七轴手臂执行不变。

这项修复仅防止误报到位，不能使失能、保护或驱动未跟随的电机自行恢复。底层原因需继续核对CAN控制帧、夹爪回包与已安装驱动；不能仅凭ROS生命周期active认定电机实际使能。

## 2026-10-31：复原同时恢复夹爪

网页“左臂复原 / 右臂复原 / 双臂归位”现在包含夹爪。每臂先规划并确认七关节到官方home，再用同一审批/缓存/碰撞/执行接口恢复同臂夹爪到用户指定的SRDF closed闭合位置；七轴与单指分两条受控轨迹，不混写。夹爪已接近目标时不重复发轨迹，仍要以新鲜反馈确认手臂与夹爪连续稳定1秒。夹爪到位容差1mm、位置窗口0.5mm，七关节原检查不放宽。失败、取消或反馈/能力失效时不继续另一臂。确认框提示闭合前清空夹爪内物品及手指。

需要上一节（下文）的夹爪JTC协议适配服务；若已部署该版，刷新网页即可使用新流程，未部署则按下文更新同名ZIP和协调服务。本次没有修改ROS执行源码、启动方式或CAN映射。

## 2026-10-31：现场夹爪执行接口不匹配修复

现场控制器为`joint_trajectory_controller/JointTrajectoryController`，但MoveIt夹爪配置为`GripperCommand/gripper_cmd`，导致规划成功后执行返回-4。新版协调器保留MoveIt规划与逐点碰撞复核、缓存/限位/速度/反馈/状态代际保护；只对已核实类型为JTC的单指路径，将最终JointTrajectory发到同臂`/<side>_gripper_controller/follow_joint_trajectory`。七轴手臂仍通过原MoveIt执行；已知`position_controllers/GripperActionController`仍使用原MoveIt通路，未知控制器类型不开放夹爪。JTC成功码0正确转换网页MoveIt成功码1，取消和响应超时沿用原保护；失败日志`GRIPPER_EXECUTION`保留控制器原码及error_string。不修改MoveIt现场配置、硬件驱动、CAN映射或零点。

更新只需替换本项目同名ZIP并重启协调服务。机械臂停稳后，在运行`start-real.sh`的协调服务终端按Ctrl+C；官方demo/驱动和rosbridge保持运行。将新版ZIP复制到Ubuntu“下载”替换旧文件，执行：

```bash
python3 -m zipfile -e ~/下载/openarm-web-ros.zip ~/openarm-web-ros
bash ~/openarm-web-ros/start-real.sh
```

英文下载目录改用`~/Downloads/`。网页强刷重连，先只规划张开，检查虚影只有目标手指变化；核实实体手臂对应和作业区后再手动空载执行。该修复未在现场验证；用户另报实体左右对应相反，尚待核对，不能因此互换按钮或CAN，也不能当作已经解决。不要使用重新激活硬件的方式更新本服务。

## 2026-10-30：腕部复原核验与夹爪开合

新版网页复原后独立确认七关节实际到位并连续稳定1秒；超时显示最大偏差，未确认则不继续另一臂。未改变官方home角度、驱动增益、零点或上下电流程，不能宣称物理重力下垂已消除。

夹爪使用`left_gripper/right_gripper`的SRDF `open/closed`目标，仍先规划、预览，再由用户点击执行。实机通过同一`/openarm_web/plan_kinematic_path`与`/openarm_web/execute_trajectory`，只允许所选`finger_joint1`，保留缓存、严格限位/速度、0.0001m起点匹配、整机碰撞复核和互斥。七关节规划路径仍不允许混入手指。服务状态的`features.gripper`按已激活且占用正确position接口的夹爪控制器逐臂开放。旧服务未开放能力时网页锁定开合按钮。位置命令不提供可靠夹紧力控制，碰撞检查只覆盖MoveIt已建模的场景。

部署：确认停稳，仅在运行`start-real.sh`的协调服务终端按Ctrl+C，官方demo/驱动、rosbridge保持。把当前同名ZIP复制到Ubuntu“下载”，替换旧文件，然后在该终端执行（英文目录用`~/Downloads/`）：

```bash
python3 -m zipfile -e ~/下载/openarm-web-ros.zip ~/openarm-web-ros
bash ~/openarm-web-ros/start-real.sh
```

强制刷新网页并重连。先只规划左右夹爪张开/闭合，检查虚影只有手指变化；确认作业区后再由人手动空载验证，不能仅凭离线测试判为现场可用。复原后应看到“手臂与夹爪已核验到位”；若失败，将日志中的实际/目标/偏差保留，不放宽检查、不重标零点。

仍下垂时，在Ubuntu新开终端2，只读核对控制器目标与实际，整个过程不发送运动：

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=1
timeout 10s ros2 topic echo /right_joint_trajectory_controller/controller_state control_msgs/msg/JointTrajectoryControllerState --once
```

左臂把`right`换成`left`。按`joint_names`核对腕部J5/J6/J7的`desired.positions`与`actual.positions`：目标本身已弯和目标正确但实际下垂需要不同处理，不能仅凭是否运动判断。未发布该主题时保留提示，勿据此重启硬件。官方对重力稳态误差的说明见[OpenArm FAQ](https://docs.openarm.dev/faq/#the-arm-doesnt-reach-the-commanded-position-or-the-end-effector-sags)；该网页当前默认2.0，现场1.0参数需以已装驱动为准，本次不套用增益数值。

## 2026-10-30：零位附近的规划起点边界修复

右臂J4实测在零位附近可能略小于0。MoveIt Humble的FixStartStateBounds会将修正前的实测起点补回返回轨迹，网页适配器原有严格轨迹校验因此拒绝整条路径。当前版本在普通规划与下电归零规划的请求副本中，先将所选臂不超过0.001rad的边界偏差收回合法范围；真实反馈保持原样，较大偏差拒绝，返回轨迹仍逐点严格检查原始限位。此修复不调整驱动增益、不改变零位标定，也不处理腕部承重下垂。

部署：机械臂停稳后，仅在运行`start-real.sh`的协调服务终端按Ctrl+C；官方demo/驱动和rosbridge保持运行。把本次新生成的同名ZIP复制到Ubuntu“下载”并替换旧文件，再执行（英文下载目录使用`~/Downloads/`）：

```bash
python3 -m zipfile -e ~/下载/openarm-web-ros.zip ~/openarm-web-ros
bash ~/openarm-web-ros/start-real.sh
```

网页强制刷新并重连，等待协调状态和运动核验就绪，先只规划右臂目标，不点击执行或下电。看到规划成功表示该规划验证通过；仍失败时贴协调服务日志，新错误会带轨迹点编号、位置和上下限。离线测试不代表现场验证通过。

## 官方实机：左右臂目标规划与双臂归位

当前新增独立实机入口 `start-real.sh`，沿用已经正常运行的原始硬件驱动和官方 MoveIt demo，不安装驱动补丁。脚本本身不使能、不回零、不切换硬件生命周期；网页点击上电/下电时，由该服务按第「上下电及规划」节的实机语义调用官方的生命周期切换（官方驱动的 `on_activate` 会自行使能和回零）。

当前网页支持真实双臂姿态显示，左右臂相同的关节/XYZ 目标规划、预览、执行和取消，以及单臂复原和双臂依次归位。笛卡尔方向按钮短按立即改变整臂蓝色虚影，长按连续调整，使用官方 URDF 副本进行本地几何逆解，不等待网络 IK；不可达时目标点与虚影一起保留最后有效姿态。实色模型保持实机反馈。松开只保留草稿；点击“规划虚影位置”后，将已经求解的七关节姿态交给官方 MoveIt 规划和检查碰撞，再单独点击上方执行。即时虚影不做碰撞检查。下方绝对 XYZ 输入、目标点与橙色路径虚影独立，不覆盖上方蓝色草稿，且只能在下方执行。一次只保留一条可执行路径。每次只控制一臂。实机上下电：下电先受控回到零位再断电，上电后自动回到该臂下电前记录的位置；另一臂断电时仍可操作已通电臂，但断电臂姿态不可信，碰撞检查不可靠。此次时间窗口修复需要更新下方 ZIP 并重启网页协调服务；只刷新网页不能更新 Python 服务。

1. 保持已跑通的实机 demo 运行；网页联调时不要同时通过 RViz 执行运动。
2. 如果旧网页协调服务或旧网页 Servo 正在运行，在它们各自终端按 Ctrl+C 停止。保持官方 demo 运行。
3. 把当前 `openarm-web-ros.zip` 复制到 Ubuntu 下载文件夹并解压：

```bash
python3 -m zipfile -e ~/下载/openarm-web-ros.zip ~/openarm-web-ros
```

4. 在一个终端启动 rosbridge。如果已经按相同环境运行，则保持原进程，不重复启动：

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
source ~/openarm-official-compare/install/local_setup.bash
export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=1
ros2 launch rosbridge_server rosbridge_websocket_launch.xml address:=0.0.0.0 port:=9090 send_action_goals_in_new_thread:=true
```

5. 在另一个终端启动新的实机服务：

```bash
bash ~/openarm-web-ros/start-real.sh
```

这个入口只需要已有 Humble/MoveIt 的 Python 依赖，不需要安装虚拟模式的 IK 环境。

6. 在 Windows 刷新网页，连接 `ws://Ubuntu的IP:9090`。Ubuntu 的 IP 用 `hostname -I` 查询。点击顶部“左臂”或“右臂”，标签随选择变化，两臂操作相同：同步当前姿态，设置关节或 XYZ 目标，先规划预览，再点击执行。默认速度和加速度缩放 5%，最大 10%。规划在服务端保留 30 秒，过期需重新规划。目标规划不需要 Servo；本次前端更新沿用现有规划/执行服务，不需要改动驱动。

笛卡尔目标使用所选臂的 TCP 和 world 坐标系，5/10/20/50 mm/s 只表示虚拟目标调整速度。本地逆解保持起始 TCP 朝向，MoveIt 从当前实测姿态规划到虚影已求解的七关节目标，增加当前关节角度 ±60° 的姿态邻域约束，并按 URDF 限位裁剪；不额外要求整条路径保持固定 TCP 朝向。前端检查轨迹终点与虚影一致，拒绝任一关节累计往返超过 90° 的结果。规划失败不开放执行，也不自动退回无约束规划。重置、切臂、同步、反馈过期会清除旧路径。路径不保证为直线。

“双臂归位”读取官方 SRDF 的 `home`，确认后以 10% 缩放先执行左臂及同臂夹爪closed闭合复原，再根据新的实测姿态规划右臂及同臂夹爪。取消或任一阶段失败即停止后续动作。归位按钮本身不会重新激活驱动，也不会调用驱动内的自动回零；上下电流程会切换硬件生命周期，按第「上下电及规划」节处理。

### 2026-10-26：独立上下电、单臂复原与到位判断修复

**本节与回位有关的修复记录已被 2026-10-27 的 D32 取代：上电不再回位，`restoring`/`verifying_restore`/`verifying_restore_stop`/`restore_incomplete` 四个阶段名与「已完成回位」的判定一起从后端和网页删除。下面的文字保留为历史记录，不再是当前行为（当前行为见第「官方实机模式」节）。**

**追加：上电后回位未到位不再一律锁死全部控制。** 用户明确了顺序：右臂下电、左臂下电均正常，右臂上电后回位 joint4 实际 0.74254、目标 0.79366 rad，偏差 0.05112 大于既有 0.05 rad 容差。按钮变灰来自后台故障联锁，不是网页事件卡住。旧逻辑把 MoveIt 已返回成功之后的位置验收超时，也当成执行结果未知并保留全局锁。

现在仅在 MoveIt 明确返回轨迹成功结束后，才允许这条复核分支：位置验收超时后，重新读取 ROS 生命周期状态，使用原有含夹爪的连续静止检查，确认该臂仍 active、反馈新鲜、无其他故障，再重新读取实际姿态。仍不在容差内时显示“已上电 · 回位未完成”（该阶段名已于 2026-10-27 随回位删除），保留该臂下电前的位置记录，结束任务并释放锁（2026-10-27 起该记录只作诊断，且不再被自动清除）。此时可以显式重新规划或下电，另一臂也按自身状态继续操作。

执行应答/结果超时、无法确认连续静止、复核时 ROS 服务不可用、反馈缺失或过期、生命周期失效、其他故障等仍锁存并保留未知结果的互斥锁。驱动、0.05 rad 到位容差和静止阈值均未改变。此修复解决位置验收失败导致所有按钮长期禁用的问题，不修复或掩盖实际跟踪偏差，也不能凭离线测试断言实机已经精确恢复原位。

更新方式：确认当前没有在途运动后，在网页协调服务终端停止旧 `start-real.sh`，将新的同名 ZIP 复制到 Ubuntu 下载目录并替换旧包，执行 `python3 -m zipfile -e ~/下载/openarm-web-ros.zip ~/openarm-web-ros && bash ~/openarm-web-ros/start-real.sh`，然后 Windows 网页强制刷新并重新连接。英文下载目录替换成 `~/Downloads/`。此更新只重启网页协调服务，沿用官方 demo 和 rosbridge；不要通过重启官方 demo 解决此网页任务锁问题，因为驱动激活会自动使能及回零。旧进程中已存在的故障不会被磁盘上的新文件自动修改。

本日追加故障显示修复：控制故障不再把最近成功读取的双臂 ROS 生命周期状态一并遮成“未知”。实机状态新增 `state_fresh`，必须本次状态读取无错误且距最后核实不足 2.5 秒；网页还检查连接和接收新鲜度。此字段只用于显示，不授予运动或上下电权限；故障锁存和结果未知时的互斥锁保留，反馈过期仍显示未知。这些 ROS 状态不等于电源电压或保持力矩测量。

一次现场报告称只依次点击了两臂下电，但状态载荷为左臂 inactive、右臂 active，且最后任务 `target:on`、`stage:fault`，故障发生在 `verifying_restore`（右 joint7 实际 -0.01507、目标 -0.73377 rad）。后端文件与当时发布包 SHA256 一致，发现一个协调进程及一个状态发布者；现有四个服务回调的离线检查方向正确。网页操作记录已清空，无法据此认定命令被反转，也不能声称两臂已成功失能。此次只修复显示并补充请求追踪，未解决或掩盖该上电恢复失败。

请求追踪：网页操作记录在发送时打印完整服务名，接收时打印服务名和后端返回的操作 JSON（含 id/arm/target）；协调服务终端打印 `POWER_REQUEST service=... id=... target=...`。出现异常时保留两端记录及 `/openarm_web/get_status` 输出，不需要为采集记录主动重复上下电。更新仍使用本页同一个 ZIP；更新服务前应先核实没有在途运动，不能靠重启清除未核实结果。

- 顶部选择左/右臂后，“上电/下电”只针对所选臂。切臂不触发上下电；切换过程仍共用运动锁，完成后已通电臂可独立规划和执行。
- 3D 区域新增“左臂复原”和“右臂复原”：确认后仅所选按钮对应的臂回到官方 `home`，不会给另一臂上电或发送轨迹。原“双臂归位”保留，需两臂都已通电。这里的 home 与上电后的行为无关：上电现在停在零位（D32）。
- 正常 `inactive` 硬件可被网页重新识别；运动权限仍按每臂 ROS 状态、新鲜反馈及故障检查决定。刷新、切标签页或返回历史页面会重新读取状态，废弃旧确认框/路径，不重发上下电和运动请求。服务仍在执行时继续显示 busy；断连不会保证物理停止。
- 断电前姿态存储在 Ubuntu 的 `parked_file`，按臂区分，关闭网页不会删除。默认文件位于 `/tmp/openarm-web-parked.json`，Ubuntu 重启可能清空；不承诺重启后记录仍在。本版本上电不读该记录、也不清除它，它只供诊断与人工恢复；Ubuntu 重启可能清空该文件。
- 修复到位静止窗口：原实现相对于轮询时刻只取最近 1 秒，又要求样本覆盖完整 1 秒，导致 100 Hz 完全静止数据在轮询错开几毫秒时也失败。现在以最新反馈时间确定窗口，并保留边界之前的一帧以覆盖完整时段；新鲜度仍对真实检查时刻计算。0.05 rad 到位容差、8 秒等待、1 秒静止窗口、0.003 rad 位置范围和 0.05 rad/s 速度阈值均未改变。超时包含最大偏差关节及数值，或反馈缺失/静止未通过原因。

若 Linux 服务已全部关闭：先把本项目 `public/downloads/openarm-web-ros.zip` 复制到 Ubuntu 下载文件夹并解压，然后按三个终端启动：终端 1 按根目录《OpenArm实机启动与使用.md》第 3 节启动已跑通的官方实机 demo（驱动激活会使能双臂并自动回零）；终端 2 运行上方 rosbridge 命令；终端 3 运行 `bash ~/openarm-web-ros/start-real.sh`。Windows 网页刷新后重新连接。方向按钮是虚影目标编辑，此流程不需要额外启动 Servo。

本次验证使用单元测试和隔离的浏览器 ROS 协议替身，未执行物理上下电或运动；现场截图超时的全部原因仍需更新后结合实际反馈核实。故障锁存不会因切页而清除。

若切到右臂仍显示“仅反馈”，表示连接的服务未声明右臂能力。确认运动已结束后，在旧网页实机服务终端按 Ctrl+C，重新解压本次 ZIP，再运行 `start-real.sh`；只刷新网页不能更新 Ubuntu 服务。

可在已加载同一 ROS 环境的终端只读查看：

```bash
ros2 service call /openarm_web/get_status std_srvs/srv/Trigger '{}'
```

预期 `mode: real`、`ready: true`、`features.trajectory.left: true`、`features.trajectory.right: true`、`features.home: true`；Servo 核实后 `jog.available.left/right` 为 `true`。状态显示仍不是实测电机供电或抱闸状态。未就绪时先看 `error` 或 `jog.diagnostic`。

执行前会重新核对硬件、CAN 映射、控制器接口、两臂新鲜反馈、轨迹起点和场景中的路径点有效性；仅接受本服务通过 MoveIt 得到、未经修改的一次性单臂轨迹。取消针对本服务转发的 MoveIt goal，不主动停用电机。网页断网不会保证机械臂立即停止，已提交的有限轨迹可能继续执行，须到 ROS 确认；网页关闭会尽力发送取消，不能代替停止确认。点动输入超过 250 ms 无心跳会请求停止；已转发的短轨迹仍可能完成余下插值。场景检查只考虑 ROS 模型和场景中已有障碍物。

执行应答超时或执行期间反馈失效会请求取消并锁存故障，停止接收新运动。先在 ROS 核实实际轨迹已结束或已取消，再重启网页实机服务；不要通过重启服务掩盖在途运动。

以上代码已做离线单元及浏览器协议替身验证；实机的规划、执行与点动已于 2026-10-23 在用户实机上验证，本次新增的上下电流程尚未在实机运行，仍需部署后核实。

### 实机点动停止确认修复与更新

以下用于此前连续 Servo 点动留下的停止故障；当前网页方向按钮已改为目标规划，不再建立 Servo 点动会话。若旧故障仍锁存，需先核实静止并更新协调服务。

若网页卡在“停止结果待核实 / 停止后未能确认连续静止”，本次已通过在线只读反馈定位到静止速度量化噪声：关节位置稳定在一个编码器计数（约 0.0003815 rad）内，速度读数仍可达 0.021978 rad/s。旧版沿用虚拟模式的 0.01 rad/s 门槛，误判为持续运动并保留全局运动锁。

新版仅将实机点动停止确认的关节速度容差调整为 0.025 rad/s；仍需 Servo 暂停成功、至少一秒完整新鲜反馈、关节位置变化不超过 0.001 rad，并保留夹爪检查。虚拟模式门槛不变。“停止点动”可对实机点动停止故障重新核实，成功后只清除该次点动的停止故障；不会清除其他执行故障，也不会自动恢复运动。

更新时先松开点动键，确认机械臂静止，在旧 `start-real.sh` 终端按 Ctrl+C。官方 demo、rosbridge 和已运行的实机 Servo 保持运行。将新版同名 ZIP 替换到 Ubuntu 的下载文件夹，再执行：

```bash
python3 -m zipfile -e ~/下载/openarm-web-ros.zip ~/openarm-web-ros && bash ~/openarm-web-ros/start-real.sh
```

英文下载目录用 `~/Downloads/`。刷新并重新连接网页，等待服务重新核实就绪。本次更新不需要重启硬件驱动或重编译 Servo；离线回归通过，更新后的物理停止确认仍需部署后核实。

## 虚拟硬件模式

适用于 Ubuntu 22.04、ROS 2 Humble 和已经运行的 OpenArm 1.0 双臂 mock demo。
只允许两组指定的 `mock_components/GenericSystem`，不支持实机。

## 更新已有安装

已安装官方逆解依赖和配套 Servo 的用户，本次 50% 碰撞限速更新只需：松开点动键并确认静止，在协调服务终端按 Ctrl+C，将当前新版 ZIP 复制到 Ubuntu“下载”并替换旧包，然后执行这一整行。demo、rosbridge 和 Servo 保持运行，无需重装依赖或重编译 Servo：

```bash
python3 -m zipfile -e ~/下载/openarm-web-ros.zip ~/openarm-web-ros && bash ~/openarm-web-ros/start-coordinator.sh
```

首次安装或更早版本按下面的完整步骤操作。

先松开所有点动键，确认机械臂静止。在旧协调服务的终端按 Ctrl+C；如有旧 Servo 终端也停止。
demo 和 rosbridge 保持运行。将新版 `openarm-web-ros.zip` 复制到 Ubuntu 的“下载”文件夹。

```bash
python3 -m zipfile -e ~/下载/openarm-web-ros.zip ~/openarm-web-ros
sudo apt install -y python3-venv ros-humble-moveit-servo
bash ~/openarm-web-ros/install-ik.sh
bash ~/openarm-web-ros/start-coordinator.sh
```

英文下载文件夹请将 `~/下载/` 改成 `~/Downloads/`。第一次安装先运行 `mkdir -p ~/openarm-web-ros`。
安装失败时保留报错，不继续启动；不要用 sudo pip。依赖只装入服务目录的 `.ik-venv`，
通过 `--system-site-packages` 使用已有 ROS，不改系统 Python。NumPy 固定为 1.26.4。
安装脚本先在该环境内更新 pip、setuptools、wheel 和 packaging，避免沿用 Ubuntu 的旧构建工具。

如果使用旧安装包遇到 `packaging 21.3` 与 `packaging>=24.0` 冲突，运行：

```bash
~/openarm-web-ros/.ik-venv/bin/python -m pip install --upgrade 'pip>=23.2,<26' 'setuptools>=68,<81' 'wheel>=0.42' 'packaging>=24'
bash ~/openarm-web-ros/install-ik.sh
```

看到 `Official IK imports OK` 后再启动协调服务。上述命令均不加 sudo。

另开终端启动双臂 Servo，保持运行：

```bash
bash ~/openarm-web-ros/start-servo.sh
```

它读取当前 demo 的 URDF、SRDF、运动学和限位参数，只启动两组 Servo；不会启动另一套控制器或发起运动。

## 只读核验

```bash
source /opt/ros/humble/setup.bash
ros2 service call /openarm_web/get_status std_srvs/srv/Trigger '{}'
```

应有 `ready: true`、`mode: mock`、`features.cartesian_jog: official-ik-servo-v1`，
`jog.available.left/right: true`，并且没有 `latched_error`。未就绪时查看 `jog.diagnostic`。
刷新网页后连接 ROS。首次联调用默认 2 档（5 mm/s 请求）短按单轴，核对实际 `/joint_states`、TCP 方向和松开停止。
离线测试通过不等于 Ubuntu 在线运动已经验证。

## 逆解与停止

官方 `enactic/openarm_control` 0.5.0 负责逆运动学。计算模型来自当前 ROS 的 1.0 URDF，
保留关节变换和限位；采用 `world` 和 `openarm_{left,right}_hand_tcp`，不使用默认 2.0 模型。
每步从实际命名关节反馈重建小目标，保持点动起始朝向，另一臂和夹爪不参与运动。
计算模型不带碰撞几何；碰撞、限位和输出滤波由使用完整 ROS 模型的 MoveIt Servo 执行。

网页 20 Hz 发送意图，服务端目标 50 Hz 计算，支持 5/10/20/50 mm/s 请求，单关节速度上限 0.3 rad/s。250 ms 租约过期、
500 ms 反馈过期、松开或状态变化时停止。停止立即拒绝后续 Servo 轨迹转发，
已经转发的有限时长轨迹可能完成余下插值；随后必须取得 Servo 暂停确认及连续静止才释放锁。
这不是实机减速或制动保证。超时或未知结果保留锁并记录故障。

网页将上述四种请求显示为 2/5/10/20 档，默认 2 档。档位仅表示速度等级，不代表实测 mm/s；20 档保持原 50 mm/s 请求的运动效果。档位名称的调整不修改协议；本次新增碰撞限速策略仍需更新 Ubuntu 安装包。

### 接近碰撞时保留最多 50% 速度

本次碰撞限速策略需要更新协调服务。服务订阅每臂 Servo 的 `collision_velocity_scale`，其原始比例记为 `raw`；`raw=1` 时不增加减速，`0<raw<1` 时设名义目标比例为 `min(raw, 0.5)`。官方逆解仍使用原请求，协调服务将求解后的七关节速度统一乘以 `min(raw, 0.5)/raw`，随后 Servo 继续应用原始碰撞比例。这样关节饱和时也会缩放整组命令，且不会提高原有保护要求的速度。`raw=0`、无效或超过 500 ms 的碰撞反馈会停止点动并阻断旧轨迹转发；启动需等待新的碰撞反馈。

例：`raw=0.8` 时协调服务额外乘 `0.625`，与 Servo 的 `0.8` 相乘为名义 `0.5`；`raw=0.056` 时不额外缩放，仍保留 `0.056`。碰撞检查、原有距离阈值、关节限位和停止保护均保留。未修改 Servo 参数或碰撞模型。

只读状态中应出现 `jog.collision_policy=cap-50-v1` 和 `jog.collision_slowdown_limit=0.5`。`jog.collision.{left,right}` 含 `raw_scale`、`effective_scale`、`input_scale` 和 `fresh`；无效或过期时仅报告 `fresh:false`。网页只在本次所选臂的有效点动期间展示新鲜比例。

网页的碰撞限速参考以所选请求速度乘 50% 计算，碰撞比例为按反馈折算的命令比例，不是测量的 TCP 速度。ROS 回调异步、反馈延迟、逆解与关节限速、Servo 滤波及控制器插值都会影响实际运动，不构成瞬时物理速度保证；本次改动尚需在 Ubuntu 虚拟硬件联调验证。

协调服务使用两个 ROS 回调线程，官方逆解由独立计算进程执行，不与 rclpy 回调共享 Python 解释器。计算进程不拥有 ROS 发布接口；主进程收到结果后仍核对反馈、租约和停止状态。启动脚本将 BLAS 计算线程设为 1；每臂首次点动在授权输出前做中性 QP 预热，结果丢弃，再以最新反馈重新锚定姿态。单步进程响应等待上限为 60 ms，总耗时超过 80 ms 仍停止，并在 `jog.solve_time_ms` 报告耗时。进程超时或失败会丢弃该计算进程，不复用迟到结果。

状态中的 `jog.compute_mode=isolated-process-v1`、`jog.max_speed=0.05`、`jog.max_joint_speed=0.3` 可用于核对安装版本；这些上限不代表实际速度已校准。

官方 QP/float32 结果在饱和时可能略超数值上限。原始速度若仅在 0.3 至 0.3001 rad/s 之间，统一缩放整组七关节速度至 0.3 rad/s，保持比例；超过 0.3001 仍停止。发送的速度上限保持 0.3，未提高物理限位或 Servo 限速。

## 上下电及规划

### 虚拟硬件模式

选中臂与同臂夹爪一起切换。下电先停止运动、连续确认静止，再停止控制器和 mock hardware。
上电核验完整新反馈、激活控制器并监测位置偏移；不发回零目标。总时限 30 秒。
伺服状态来自 ROS 控制器，不表示 24V、电流或抱闸反馈。

### 官方实机模式

实机上下电是另一套语义，由 `start-real.sh` 启动的同一个服务提供：只有状态里 `features.power=true` 时网页才启用按钮，是否可用以按钮状态为准。两次切换都是真实运动（上电那次运动来自官方驱动通电后的回零，之后的自动回位已删除）。

- 下电：停止 MoveIt 轨迹 → 等该臂停稳 → **记录当前位置**（必须先记录再回零，回零本身会改变姿态）→ 规划并执行受控回到零位 → 停用关节与夹爪控制器 → 给该臂断电。
- 上电：给该臂通电 → 官方驱动的 `on_activate` 同时使能并回零 → 等零位静止 → 恢复关节与夹爪控制器 → 核验该臂已激活后结束（停在零位，不再回到下电前记录的位置）。

顺序不能颠倒：官方驱动一通电就开始回零，控制器必须等零位停稳后再激活，否则会认领一台仍在运动的机械臂。

- 零位判据只看该臂七个转动关节，容差 0.05 rad、等待上限 8 秒；超时后先复核是否静止：已静止且每个关节偏差不超过 0.3 rad（约 17°）就继续并如实报出最大偏差，仍在动或偏差更大才按「结果未知」锁存故障。官方驱动会把夹爪停在 0.044，夹爪不参与零位判据，也不在上下电时被单独命令。
- 记录保存在 ROS 参数 `parked_file`（默认 `/tmp/openarm-web-parked.json`），按臂写 `{"pose": {关节: 弧度}, "at": 时间}`，原子落盘。文件缺失、损坏、键集合不符或数值不完整一律按「没有记录」处理。记录只用于诊断与人工恢复（`tools/diagnose-restore.py`、`tools/capture-controller-restore.py` 与人工规划恢复），上电既不读它、也不清除它。
- 删除上电回位（2026-10-27）之后，上电的失败模式只剩三种：等零超时、连续静止未确认、开关后的最终 ROS 状态核验失败，三者一律锁存故障；都不会自动停控制器或断电。
- 断电只拒绝那一臂：该臂不能规划、执行或点动（它的 `/joint_states` 冻结在最后一个值，而且断电后可以被推动，反馈姿态不可信），另一臂照常可用。另一臂断电时不再跳过运动：下电照常受控归零、上电照常在零位结束，但确认框、状态行与操作记录都会写明「另一臂处于断电状态，姿态不可信，本次运动的碰撞检查不可靠」。
- 下电前网页要求确认，并提示断电后该臂立即失去保持力矩、可能在重力下掉落，请先托住/支撑该臂；没有支撑勾选框，断电后该臂可以手动推动。
- 30 秒是每次运动的下限而不是总时限：规划完成后按轨迹时长自动放宽本次操作的期限。
- 逃生通道（命令行专用，网页上没有按钮）：`ros2 service call /openarm_web/left_force_disable std_srvs/srv/Trigger '{}'`，右臂换成 `/openarm_web/right_force_disable`。它跳过归零、停控制器并直接断电，只在服务已读过 ROS 状态时可用，且只能接手已无人持有的锁——有活动操作持锁时会被拒绝。断电成功会清除故障锁存，这是唯一的清除路径。

网页规划执行经过 `/openarm_web/execute_trajectory`，与点动、上下电共用同一个互斥锁。
网页双臂归位也使用该接口，按官方 SRDF 的 `home` 目标依次规划执行左臂和右臂，速度缩放 10%，不改变夹爪目标。未增加双臂十四关节执行接口；归位按钮本身不会切换硬件生命周期；上电流程现在停在零位，不再自动回位，需要时用规划面板按当前姿态手动走过去。
RViz 和直接 ROS 客户端能绕过该锁，联调时只使用一个控制界面：RViz 的 MoveIt 走自己的执行通道，上下电过程中不要并行操作同一台机械臂。
故障时先核实组件、控制器和关节反馈，再重启协调服务；重启不会自动恢复使能或运动。若断电后故障锁仍未清除，用上面的逃生通道处理。
## 官方WebXR输入接现有1.0 ROS（新增入口）

依赖已在本机Ubuntu ~/dora-openarm-data-collection/.venv 安装并跑通的官方 dora-openarm-webxr。安装包不下载/重装官方依赖，不改变已安装官方源码、CAN、驱动或电源流程。更新ROS包后，保持实机demo、rosbridge（call_services_in_new_thread=true/default_call_service_timeout=5.0）和现有start-real.sh、start-servo.sh --real分别运行。先用RViz逐臂规划/执行实际SRDF hands_up；home全零位附近可能触发Servo奇异保护。

停止旧的官方XR终端（只停止Dora，不停止实机驱动），运行：

    bash ~/openarm-web-ros/start-official-webxr.sh --preview

Quest仍用Windows已有转发的 https://192.168.137.1:8444/ 根路径。此入口使用官方浏览器/WebRTC/Dora节点，增加只在内存提供的参考空间UUID、视图可见性、挑战应答和状态面板。不是enactic官方认证的1.0驱动。预览模式不发布运动topic、不调用vr_start；握持手柄可看到状态，不会驱动实机。

确认预览/双手输入正常后，停止此Dora终端，显式执行：

    bash ~/openarm-web-ros/start-official-webxr.sh --real

刷新Quest网页，点Start进入。松开双手握持键并保持追踪，按左X申请现有ROS VR租约；没有新X按键不会自动启用。按住对应握持键才跟随，松手保持；B停止。本轮未映射夹爪扳机。坐标reset、输入/反馈过期或故障停止后，必须松开并新按X恢复；B按住不允许启用。单臂小幅测试后才验证双臂。

真实控制消费官方WebRTC原始帧，使用运行中实际v1 URDF的HandMapper/FK，不使用/webxr_preview的v2已转换PoseStamped，也不额外套用v2 J5偏移。原5mm/s、0.05rad/s、50mm/30deg、组合碰撞/停止锁等ROS安全合同不变。挑战应答拒绝超龄输入。一次只接纳一个headset peer。

停止通过停止续帧触发现有ROS250ms watchdog，然后Servo暂停/连续静止核验；不是立即切断电源。不会自动停止硬件控制器/下电。因原vr_stop没有token，桥不在所有权不明时调用全局停止。实机停止结果仍必须由新鲜ROS状态确认。脚本不会自动启动驱动、使能或回零。

原输入测试 .official-xr/dataflow.yaml 和原monitor文件仍保留。回退可Ctrl+C新入口，再在已激活官方venv的仓库目录运行 dora run .official-xr/dataflow.yaml。新入口的配置单独保存在 .official-xr/adapter-dataflow.yaml；原有文件不覆盖。
