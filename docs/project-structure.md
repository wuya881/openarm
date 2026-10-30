# 当前项目结构

本次只整理代码职责和目录，现有操作、服务地址、规划/执行顺序、上下电安全流程及界面布局保持不变。

```text
openarm-web/
├─ index.html                    页面结构与全部原有控件
├─ src/
│  ├─ main.js                    应用状态和操作编排
│  ├─ robot-workspace.js         三维场景、虚影、TCP、轨迹预览
│  ├─ robot-verification.js      ROS参数、硬件和模型一致性核验
│  ├─ ros.js                     ROS WebSocket连接与服务请求
│  ├─ cartesian-*.js             本地虚影目标编辑、逆解与路径约束
│  ├─ motion*.js                 目标约束、起点变化及输入模式规则
│  ├─ feedback.js / telemetry.js 实际关节反馈和表格显示
│  ├─ home*.js                   固定home目标与复原流程
│  ├─ power.js                   上下电面板、确认与操作准入
│  ├─ execution.js               执行结果和取消管理
│  ├─ ros-jog-state.js           共享方向工具及保留的旧会话逻辑
│  ├─ style.css                  全局布局
│  ├─ ros-console.css            控制区样式入口及响应式覆盖
│  ├─ styles/                    home/power/motion/feedback四类样式
│  └─ *.test.js                  当前功能单元测试
├─ ros/                         Ubuntu服务、实机/模拟协调器及测试
├─ public/model/                官方模型、来源和许可证
├─ public/downloads/            当前ROS部署包
├─ tools/                       页面回归、模型夹具与ROS打包工具
└─ docs/
   ├─ history/screenshots/      保留的搭建过程截图与索引
   ├─ history/legacy/
   │  └─ continuous-jog/        旧点动前端及可运行的原测试
   └─ project-structure.md       模块职责与结构说明
```

## 为什么这样拆

- `main.js`保留真实操作的状态和执行顺序；三维模块只接受传入的姿态/路径来显示，不发送ROS指令。
- ROS核验模块返回模式与SRDF，页面是否解锁仍由原有流程判断，不提前开放上下电或执行。
- 样式按面板分文件，加载顺序保持。只删除被后续同优先级规则完全覆盖的声明，不改变计算后的布局。
- 旧`ros-jog.js`与`jog-speed.js`已被本地虚影编辑流程替代；连同两份测试归入历史目录。共享`ros-jog-state.js`及ROS端Servo服务仍有引用，保留原位。
- 历史截图、模型和ROS代码不随本次整理移动。部署与回归工具的用法见仓库README。

## 验证

在项目根目录运行`npm test`、`npm run build`和`python -B -m unittest discover -s ros -p test_*.py`。旧前端测试仍自动发现，测试覆盖没有因为归档而减少。

页面回归入口是`tools/check-real-console.cjs`与`tools/check-console-layout.cjs`；前者使用协议替身，后者禁止ROS连接。布局工具支持`OPENARM_WEB_URL`及`OPENARM_LAYOUT_REPORT`，输出16组窗口/模式的几何信息，可比较整理前后结果。

版本回退使用仓库的Git提交历史。真实硬件部署后的规划与执行仍需现场验证，离线回归不能替代实机核验。
