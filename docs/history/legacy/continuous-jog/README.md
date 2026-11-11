# 历史连续点动前端

这套`RosJogPanel`曾通过ROS点动会话持续发送指令；当前页面已经使用`src/cartesian-target-panel.js`编辑本地虚影，并显式规划、执行，因此当前main.js没有引用本目录。

2026-10-30从src移入的文件：ros-jog.js、jog-speed.js及其两份测试。只调整了指向共享`src/ros-jog-state.js`的相对导入，旧行为与测试保留，根目录`npm test`仍会运行这些测试。

`src/ros-jog-state.js`中的方向键/向量工具仍被当前功能使用，ROS端Servo相关服务也仍存在，本轮没有删除它们。历史文件不是当前页面入口，不要把它们重新接入现用按钮。

原始文件及移动清单备份在工作区`_archive/2026-10-30-project-structure-before`；旧验证记录中的src路径表示当时的位置，原记录不改写。
