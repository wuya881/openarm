# OpenArm Linux 部署

控制平台与 Quest 连接到互通的局域网。控制平台运行工作台、VR 仿真和官方 Dora。Quest 从平台的局域网 IP 访问 `https://平台IP:8447/real-preview/`。

## 第一次部署

Ubuntu 22.04 的新平台先查看 CPU 架构，再安装系统依赖。下列步骤需要网络，首次安装会下载 Python 包和编译 CAN 库。

```bash
uname -m
sudo apt update
sudo apt install -y git curl ca-certificates python3 unzip openssl \
  build-essential cmake pkg-config iproute2 can-utils util-linux \
  libgl1 libglib2.0-0
curl -LsSf https://astral.sh/uv/install.sh | sh
export PATH="$HOME/.local/bin:$PATH"
```

本地开发源码对应的官方 Dora 基线提交为 `e895c2e12488033f30907dafed0ca332e97974c2`。在尚无 Dora 仓库的新平台执行下面的命令，获取该提交和它锁定的子模块，然后安装独立的 Python 3.12 环境。[官方安装步骤](https://docs.openarm.dev/tutorial/setup/)

```bash
cd ~
git clone --no-checkout https://github.com/enactic/dora-openarm-data-collection.git
cd ~/dora-openarm-data-collection
git checkout e895c2e12488033f30907dafed0ca332e97974c2
git submodule update --init --recursive
uv sync --locked
bash nodes/dora-openarm-webxr/example/prepare_tls.sh "$(hostname).local"
```

已有在该平台验证通过的 Dora 仓库时，沿用它的版本及配置。实机启动前核对 `modules/robot-pedestal.yaml` 的 CAN 映射与实体接线。官方驱动默认左臂 `can1`、右臂 `can0`，节点里的 `--can-interface` 优先于驱动配置。1.0 的关节与夹爪适配需要按当前已跑通的配置迁移。

把 `openarm-web-ros.zip` 放到平台家目录，再解压和检查。

```bash
python3 -m zipfile -e ~/openarm-web-ros.zip ~/openarm-web-ros
bash ~/openarm-web-ros/start-linux.sh check
```

看到 `OPENARM_LINUX_CHECK_OK` 说明本地依赖、已安装官方前端和预设通过检查。网站静态资源和 Linux 启动器都在 ZIP 中，官方 Dora 及其 Python 环境通过上面的步骤安装。

官方仓库默认放在 `~/dora-openarm-data-collection`。如果在其他目录，在启动器命令所在终端设置 `OPENARM_DORA_DIR` 为实际路径。若实机使用其他启动配置，给工作台终端设置 `OPENARM_DORA_CONFIG` 为同一个配置名或绝对路径。

## 启动

终端 1 启动工作台和仿真。先查看本机的 IPv4 地址，再输入用于连接 Quest 的网卡地址，省略 `/24` 等前缀长度。下面命令启用只读实机反馈，适用于实体左臂 `can1`、右臂 `can0` 的机器。用 `Ctrl+C` 退出终端 1 的两个进程。

```bash
ip -br -4 addr
read -r -p '输入这台 Linux 的局域网 IPv4 地址: ' openarm_ip
bash ~/openarm-web-ros/start-linux.sh start --listen "$openarm_ip" --can-feedback --swap-can
```

默认允许同一 `/24` 网段的客户端。可用 `--clients CIDR` 指定网段，并用 `--cert FILE --key FILE` 指定 Quest 信任且覆盖平台 IP 的 TLS 证书和私钥。未提供时，工作台会生成对应 IP 的自签名证书。浏览器需认可该 HTTPS 地址才能使用 WebXR。工作台监听 TCP `8447`，Quest 也需要能直连平台的 WebRTC UDP 候选端口。[官方 WebXR 网络与证书说明](https://docs.openarm.dev/tutorial/data-collection-webxr/)

终端 2 用于实机。首次使用先按官方步骤准备仓库内 WebXR TLS 证书，并确认两路 CAN 已开启、接线与实机配置相符。启动实机时机械臂会移动到 Dora 配置的启动位，确保工作空间已清空。

```bash
bash ~/openarm-web-ros/start-linux.sh real
```

启动器根据本机官方 WebXR 和 pedestal 配置生成工作台实机数据流，仿真与实机共同使用 1.0 运动学模型。运行 `bash ~/openarm-web-ros/start-linux.sh check-real` 可在没有设备时检查环境。实机 WebXR 后端使用本机 TCP `8443`，官方采集界面使用 `8000`。日常使用时保留两个终端，Quest 打开工作台 `8447` 地址。Dora 完成启动并报告双臂关节后，首页会自动跟随实测姿态。VR 仿真只在头显里更新虚拟模型。先松开两键，再扣前扳机对齐，侧握键控制手臂跟随。启动前核对现场 1.0 配置及左右臂电机通信。
