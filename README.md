# OpenArm 1.0 双臂运动控制台

基于 Three.js、ROS 2 Humble、MoveIt 和 rosbridge 的双臂调试网页。

## 功能

- 官方机械臂三维模型、坐标轴、双臂TCP及实时关节反馈。
- 左右臂关节/XYZ目标规划、虚影预览、显式执行与取消。
- 笛卡尔虚影目标调整，慢/快两档；松开不会规划或驱动实机。
- 单臂复原、双臂依次归位，以及带确认和状态核验的上下电流程。
- 左侧大三维画面，右侧上下电及运动控制；模式切换保持尺寸。

## 启动网页

安装支持当前Vite版本的Node.js后，在仓库根目录执行：

```bash
npm ci
npm run dev
```

访问 http://127.0.0.1:5173/ 。Windows也可双击 `start-web.cmd`。
网页连接栏填写Ubuntu rosbridge地址。仓库中的地址是局域网示例，需按现场修改。

## Ubuntu与实机

完整驱动启动及CAN操作见 [实机启动与使用](OpenArm实机启动与使用.md)，协调服务配置见 [ROS部署说明](ros/README.md)。驱动和MoveIt不包含在本仓库中。

目标规划固定保留默认缩放：实机5%、虚拟硬件15%；归位独立10%。慢/快只调整虚影目标。实际运动须先规划，再单独点击执行。

上电时官方驱动会自动回零，且该过程不经MoveIt避障；本版本上电后停在零位，不自动返回断电前姿态。下电会先受控归零再失能，失能后机械臂需支撑。网页操作不代表切断24V，抱闸反馈未接入，也不代替硬件急停。

## 测试与构建

```bash
npm test
python -B -m unittest discover -s ros -p "test_*.py"
npm run build
```

可选浏览器回归使用本机Chrome和Playwright。自行安装Playwright，或将 `OPENARM_PLAYWRIGHT_MODULE` 指向已有Playwright模块的绝对路径；先运行网页开发服务器，再执行：

```bash
node tools/check-console-layout.cjs
node tools/check-real-console.cjs
```

以上两个浏览器脚本使用离线页面/ROS协议替身，不操作真实硬件。测试通过不代表完成实机现场验证。默认访问5173端口，可用 `OPENARM_WEB_URL` 指定另一个本地测试地址；生成的测试报告与额外截图不纳入版本控制。

Ubuntu部署包由 `ros/` 生成，不提交重复压缩包：

```powershell
powershell -ExecutionPolicy Bypass -File tools/package-ros.ps1
```

脚本自动创建 `public/downloads/` 输出目录；重新构建网页后会同步到dist。

## 项目结构

| 目录 | 用途 |
| --- | --- |
| src | 前端源码与单元测试；三维渲染、ROS模型核验独立成模块 |
| src/styles | 复原、电源、运动和反馈样式 |
| ros | 协调服务、部署脚本与后端测试 |
| public/model | 官方模型、来源及模型许可证 |
| tools | 核心回归、FK测试夹具与ROS打包工具 |
| docs/references | 后端模型一致性测试所需的两份URDF快照 |
| docs/screenshots | 当前页面示例及浏览器回归输出 |
| docs/history/legacy/continuous-jog | 旧连续点动源码与保留的回归测试 |

结构与职责见[项目结构说明](docs/project-structure.md)。

## 当前修复与验证范围

运动状态灯按连续位置反馈区分运动、静止和未知，仅用于显示。同步目标与规划起点针对零位边界附近不超过0.001rad的偏差构造合法副本，原始反馈保留；轨迹仍逐点执行严格限位检查。

最新右臂边界修复已通过离线测试，Ubuntu实机效果待部署核验；腕部承重下垂问题仍在排查。此次结构整理保留界面和控制流程。

## 页面示例

![关节与XYZ目标](docs/screenshots/console-priority-numeric.png)
![笛卡尔虚影调整](docs/screenshots/console-priority-jog.png)
![移动端](docs/screenshots/real-console-mobile.png)

截图来自协议替身验证，不作为实机运动证明。

## 模型来源

模型来自 [enactic/openarm_description](https://github.com/enactic/openarm_description)。来源提交、路径和Apache-2.0许可证随模型保存在 `public/model/source.json` 及模型子目录的 `LICENSE.txt` 中。仓库未另行授予项目自有代码开源许可证。

本仓库仅保留项目运行、部署及核心验证所需文件；不包含智能体设置、聊天记录、机器依赖环境、缓存、工作台账或历史备份。
