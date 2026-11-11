# OpenArm 1.0 重力前馈首轮部署

此包已实现原生计算、effort 控制器和低比例验证会话。Windows 本地测试
覆盖数学和协议，Ubuntu 的实际 ROS 编译和电机方向需要现场核验。
默认会话 scale=0.1，最大允许0.25，分别表示模型重力的10%和25%。
这不是完整补偿或已完成灵活双臂跟随的验收结果。

## 先编译

退出 Quest 实机跟随。将同名新版 ZIP 复制到 Ubuntu 主文件夹，
终端4停止协调器，更新文件，然后重启协调器。原实机 demo 保持运行，
为 prepare 提供真实 URDF。另开终端执行

```bash
bash ~/openarm-web-ros/build-gravity.sh
```

成功标志 GRAVITY_BUILD_OK。它只读导出模型并在项目内安装插件，
不调用控制器切换、运动或电机电源服务。日志在 .gravity-log，
构建在 .gravity-build，安装在 .gravity-install。
源码前后备份保留于 Windows _archive/2026-11-04-openarm-gravity-before。

## 有计划地重启原 demo 以发现新插件

新插件所在目录必须进入 controller_manager 进程的环境。构建成功后，
退出 VR，先在 RViz 对两臂逐一规划回零、确认路径并执行至安全静止位。
原 demo 关闭和重启会影响真实电机，重启激活还会自动回零。
确认机械臂下方无人及机械臂有合适支撑，再停止终端2原 demo。
在终端2运行

```bash
bash ~/openarm-web-ros/start-demo-with-gravity.sh
```

该入口只在原启动方式前增加项目插件环境。原硬件库路径仍核验为
openarm-official-compare。保留左can0、右can1和CAN-FD参数。
如果原 driver 仍在运行，脚本拒绝重复启动。

demo、rosbridge、协调器、Servo、WebXR按现有顺序就绪后，
先保持实机零位及 VR stopped。重力单独用一个终端运行

```bash
bash ~/openarm-web-ros/start-gravity.sh --scale 0.1
```

脚本只加载并激活 openarm_gravity/GravityController，原 JTC 继续持有 position。
只核验原插件、模型和十四个 effort 接口后才发低比例心跳。
首轮观察零位的运动方向与各关节保持偏差，再由 RViz 逐臂规划举手，
确认补偿不会增加下沉或引发抖动。方向和单位尚待这一步实测。
若姿态变差，退出 VR，在重力会话终端按 Ctrl+C。
会话请求 VR 停止并渐变清零，成功打印 GRAVITY_ZERO_CONFIRMED。

## 稳定后启用 VR

重力窗口持续显示 GRAVITY_STABLE，身体和双臂均静止后，
在 Quest 点 Start，松开两侧握持键，再短按左X。
VR重新捕获补偿后的保持偏差，活动期间冻结补偿比例。
补偿状态过期、比例改变或故障会让 VR 停止转发。
先检验松手保持，再检验单臂小幅移动，最后验证双臂。
首版保留5mm/s和原练习范围，扩大范围须以实际跟踪与停止验收为依据。

## 限制和故障处理

原生控制器按真实完整 URDF 的质量、质心、固定工具和 mimic 计算世界-Z重力，
没有复制 OpenArmX 的电机方向或20/7/2Nm上限。
本项目验证上限为近端2Nm、腕部0.5Nm，变化率各1和0.25Nm/s。
这些是首轮调试上限，不是电机额定值。动力学假设 world Z 物理向上，
URDF广义力符号与当前驱动直接MIT坐标一致，需低比例核验。

心跳和关节反馈必须新鲜、时间戳前进、模型hash一致。
断流、时钟异常、非有限值或模型计算失败会锁定故障并在控制循环内渐变清零。
再次运行前需结束原重力会话并确认零输出。普通会话退出先清零再停此控制器，
外部强制停用则同步置零。失败不自动停原位置控制器或断电。
总线或整台控制进程失效仍依赖硬件本身的保护，软件无法保证继续更新。

架构参考

- OpenArmX gravity package
  https://github.com/openarmx/openarmx_ros2/tree/6.0_basic/openarmx_gravity_comp
- OpenArmX VR package
  https://github.com/openarmx/openarmx_teleop_vr

重力数学与控制器是本项目独立实现，参考包原许可证保存在 downloads。
