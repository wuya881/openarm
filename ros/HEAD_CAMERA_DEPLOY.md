# USB 摄像头部署（Ubuntu 平台与 VMware）

已部署绿色 VR 工作台的 Ubuntu 平台可接入两台腕部相机和一台头部或俯视相机。两腕默认 800×600 MJPEG。RealSense 彩色流可单独配置格式、分辨率和帧率。本机 VMware 三路预览步骤见第 7 节。

网页预览目标为每路 15 帧/秒。每张图加载完成后才请求下一张，实际更新速度取决于相机、平台负载和网络。相机离线时每 2 秒重试。预览只显示最新画面，训练录制需要另接原始相机流。

Quest 的「实机跟随」中，头部全景在上方，左腕与右腕并列在下方。可在网页首页「观察视角」依次遮挡镜头核对顺序。某一路失去新画面时，对应区域应提示中断，其余两路应继续更新。若拔插后设备未恢复，可重新插入相机并重启工作台。

## 0. 已部署的 Ubuntu 平台接入三路

在已部署的平台上，按 U 盘《Ubuntu部署操作手册》备份并覆盖解压新版工作台。双击桌面的「OpenArm-配置摄像头」进入配置。

也可在工作台停止后运行下面的命令。脚本依次询问右腕、左腕和 RealSense。每路按回车进入拔插和识别，或输入 `s` 再回车跳过。跳过的相机可以继续插着，已有配置会保留。脚本使用实际 USB 路径绑定选中的相机，RealSense 使用 640×480 YUYV 15 fps 彩色模式。选中的相机会同时取流测试，通过后统一保存。看到「本次 N 路测试通过，已保存」后，可按第 4 节启动工作台。

```bash
python3 ~/openarm-web-ros/setup_cameras.py
```

仅查看已接入的相机、节点和支持的模式时，运行 `python3 ~/openarm-web-ros/setup_cameras.py --list`。更换 USB 插口后重新配置。若并发测试失败，保留终端打印的日志目录，并运行 `lsusb -t` 查看 USB 连接和速率。

## 1. 从 U 盘复制并升级（终端 1）

将 U 盘中的 openarm-web-ros.zip 复制到 Ubuntu 的“主文件夹”。需要安装快捷方式时也复制 openarm-launchers.zip。已跑通的 Dora、ROS 和前端可继续使用。

先通过原有关闭方式结束实机控制，再在旧工作台终端按 Ctrl+C；关闭占用相机的预览软件。下面只备份、升级文件和安装相机依赖，不会启动电机。

```bash
sudo apt update
sudo apt install -y ffmpeg v4l-utils unzip
(
  set -e
  test -d "$HOME/openarm-web-ros"
  test -f "$HOME/openarm-web-ros.zip"
  unzip -tq "$HOME/openarm-web-ros.zip"
  if [ -f "$HOME/openarm-launchers.zip" ]; then unzip -tq "$HOME/openarm-launchers.zip"; fi
  backup="$HOME/openarm-camera-backup-$(date +%Y%m%d-%H%M%S)"
  mkdir "$backup"
  cp -a "$HOME/openarm-web-ros" "$backup/"
  if [ -d "$HOME/openarm-launchers" ]; then cp -a "$HOME/openarm-launchers" "$backup/"; fi
  if [ -f "$HOME/.config/openarm/cameras.env" ]; then cp -a "$HOME/.config/openarm/cameras.env" "$backup/"; fi
  unzip -oq "$HOME/openarm-web-ros.zip" -d "$HOME/openarm-web-ros"
  if [ -f "$HOME/openarm-launchers.zip" ]; then unzip -oq "$HOME/openarm-launchers.zip" -d "$HOME"; fi
  printf '\n升级完成，备份目录：%s\n' "$backup"
)
bash "$HOME/openarm-web-ros/start-linux.sh" check
```

看到 OPENARM_LINUX_CHECK_OK 表示工作台依赖检查通过；这一步不检查相机和头显。覆盖解压会保留 .workbench-tls 证书目录，Dora 目录和机械臂参数不变。若任一命令报错，先处理错误，不继续启动。

## 2. 在平台重新识别相机（只做一次，终端 1）

两台相机分别直插平台 USB 口，沿用已验证的“分别直插”方式。本机与虚拟机的 USB 路径不同，不能照搬虚拟机路径或凭 /dev/video0 判断左右。

先只插右腕相机，运行下面两行，记下完整 video-index0 路径。保持右腕不动，再插左腕，重复两行，新增路径就是左腕。两台相机序列号相同，不用 by-id 区分。

```bash
v4l2-ctl --list-devices
ls -l /dev/v4l/by-path/*video-index0
```

把下面整块粘贴到终端。提示时粘贴刚查到的完整路径，不要粘贴箭头后的内容。头部相机未连接时直接回车。RealSense 有多个视频节点，请选已用 `v4l2-ctl` 和取图确认的彩色节点。

```bash
(
  set -e
  read -r -p '右腕相机完整 by-path 路径：' right
  read -r -p '左腕相机完整 by-path 路径：' left
  read -r -p '头部相机完整 by-path 路径（没有就回车）：' head
  test -n "$right" && test -n "$left" || { echo '左右腕路径不能为空'; exit 1; }
  seen='|'
  for device in "$right" "$left" "$head"; do
    [ -n "$device" ] || continue
    case "$device" in
      /dev/v4l/by-path/*video-index0) ;;
      *) echo "请使用 video-index0 的完整 by-path 路径：$device"; exit 1 ;;
    esac
    test -c "$device" || { echo "找不到相机：$device"; exit 1; }
    actual=$(readlink -f -- "$device")
    case "$seen" in *"|$actual|"*) echo '两个视角不能选择同一台相机'; exit 1 ;; esac
    seen="$seen$actual|"
  done
  mkdir -p "$HOME/.config/openarm"
  config="$HOME/.config/openarm/cameras.env"
  temp=$(mktemp "$HOME/.config/openarm/cameras.env.XXXXXX")
  trap 'rm -f -- "$temp"' EXIT
  printf 'export OPENARM_RIGHT_WRIST_CAMERA=%q\nexport OPENARM_LEFT_WRIST_CAMERA=%q\nexport OPENARM_HEAD_CAMERA=%q\n' "$right" "$left" "$head" > "$temp"
  mv -- "$temp" "$config"
  echo "相机配置已保存：$config"
)
```

以后固定这些 USB 插口。换插口或增加头部相机时，停止工作台后重新运行本节，填入全部路径。配置文件优先于终端里同名环境变量，由手动启动和快捷启动共同读取。

如头部接 RealSense，且确认彩色流支持 640×480 YUYV 15 fps，在 `cameras.env` 末尾追加以下设置。其他相机可用各自变量名加 `_FORMAT`、`_SIZE` 和 `_FPS` 配置。默认输入为 `mjpeg`、`800x600`，帧率由设备选择。第 2 节重写配置后，应补回相机的专用参数。

```bash
cat >> "$HOME/.config/openarm/cameras.env" <<'EOF'
export OPENARM_HEAD_CAMERA_FORMAT=yuyv422
export OPENARM_HEAD_CAMERA_SIZE=640x480
export OPENARM_HEAD_CAMERA_FPS=15
EOF
```

## 3. 同时取流检查（终端 1，工作台仍保持关闭）

```bash
(
  source "$HOME/.config/openarm/cameras.env" || exit 1
  variables=(OPENARM_RIGHT_WRIST_CAMERA OPENARM_LEFT_WRIST_CAMERA OPENARM_HEAD_CAMERA)
  labels=(right left head)
  logs=$(mktemp -d /tmp/openarm-cameras.XXXXXX)
  started=()
  pids=()
  for i in "${!variables[@]}"; do
    variable=${variables[$i]}
    device=${!variable}
    [ -n "$device" ] || continue
    format_var=${variable}_FORMAT
    size_var=${variable}_SIZE
    fps_var=${variable}_FPS
    input=(-input_format "${!format_var:-mjpeg}" -video_size "${!size_var:-800x600}")
    if [ -n "${!fps_var:-}" ]; then input+=(-framerate "${!fps_var}"); fi
    if [ "${#pids[@]}" -gt 0 ]; then
      if [ "$i" -eq 2 ]; then sleep 2; else sleep 1; fi
    fi
    timeout 25s ffmpeg -nostdin -hide_banner -nostats -f v4l2 "${input[@]}" -i "$device" -t 15 -f null - > "$logs/${labels[$i]}.log" 2>&1 &
    pids+=("$!")
    started+=("${labels[$i]}")
  done
  if [ "${#pids[@]}" -eq 0 ]; then echo '没有配置摄像头'; exit 1; fi
  failed=0
  for i in "${!pids[@]}"; do
    if wait "${pids[$i]}"; then result=0; else result=$?; failed=1; fi
    printf '\n%s 相机退出码：%s\n' "${started[$i]}" "$result"
    tail -n 4 "$logs/${started[$i]}.log"
  done
  echo "本次日志：$logs"
  if [ "$failed" -eq 0 ]; then echo '全部相机同时取流通过'; else echo '同时取流未通过，暂不启动工作台，保留日志排查'; fi
  exit "$failed"
)
```

左右都退出码 0 且有连续帧才算通过。第三台需要重新进行三路同时测试，不能用两路结果代替。出现 Broken pipe 时先核查 USB 插口、供电和占用。若提示 Permission denied，运行 sudo usermod -aG video "$USER"，注销 Ubuntu 后重新登录再测，不要用 sudo 启动工作台。

## 4. 每天手动启动（终端 1）

平台与 Quest 连接同一个 Wi-Fi；不能是禁止设备互访的访客网络。查出平台 Wi-Fi IPv4，输入平台地址，不要输入路由器或 Windows 的地址。

```bash
ip -br -4 addr
read -r -p '输入平台 Wi-Fi IPv4（不带 /24）：' openarm_ip
bash "$HOME/openarm-web-ros/start-linux.sh" start --listen "$openarm_ip"
```

保持终端打开。Quest 浏览器手动打开终端显示的 WEBXR_WORKBENCH_URL，即 https://平台IP:8447/real-preview/。按原先已跑通的方法处理证书并进入 VR。IP 变化后用新 IP 重启，网页也换为新地址。

此命令与新版「OpenArm-VR工作台」都直接启动工作台和虚拟控制。连接实机后，使用「OpenArm-启动实机」在确认后配置 CAN 并启动 Dora。需要首页 CAN 反馈时按启动手册使用手动启动参数。相机自动读取已保存的配置，浏览器由用户打开。

仅需重新安装快捷方式时运行（手动启动不需要）：

```bash
bash "$HOME/openarm-launchers/install.sh"
```

## 5. 现场验收与关闭

1. “观察视角”中已配置的相机都有实时画面。依次遮挡镜头，确认右腕、左腕和头部或俯视对应正确。
2. 进入 VR 仿真，检查头显、手柄和虚拟机械臂响应。仿真中显示虚拟机械臂和控制状态。
3. 连续运行至少 10 分钟，观察中断或手柄延迟；原生平台负载和 Wi-Fi 传输尚需现场验证。
4. 工作台终端 Ctrl+C 结束，后台相机进程随之关闭。重启自动读取相机配置。

原始最新图片路径是同一平台的 /camera/right-wrist.jpg、/camera/left-wrist.jpg；返回 503 表示未配置或当前没有新帧。训练所需视频、关节状态、动作及时间戳同步保存不在本次升级内，数据不会存到 U 盘或数据集目录。

## 6. 回退

停止工作台及实机控制。在 Ubuntu 文件管理器找到第 1 步打印的 openarm-camera-backup-时间 文件夹，把当前 ~/openarm-web-ros 改名保留，再把备份中的 openarm-web-ros 复制回主文件夹；如使用快捷方式，也同样恢复 openarm-launchers。

按 Ctrl+H 显示隐藏文件。若备份有 cameras.env，复制回 ~/.config/openarm/；否则把新增的 ~/.config/openarm/cameras.env 改名保留。随后沿用升级前的启动方式，不覆盖或重装已跑通的 Dora 配置。

## 7. 本机 VMware 的 RealSense 三路预览

VMware 已测得右腕、左腕以 800×600 MJPEG、RealSense 彩色以 640×480 YUYV 15 fps 同时取流。左腕曾出现解码坏帧，连续稳定性仍待验证。工作台按右腕、左腕、头部顺序打开设备，三路都配置时分隔约 1 秒和 2 秒。

如果已保存并验证三路配置，只升级预览时，停止旧工作台、复制新版 ZIP 到主文件夹，执行 `unzip -tq ~/openarm-web-ros.zip && unzip -oq ~/openarm-web-ros.zip -d ~/openarm-web-ros`，然后沿用本节的启动命令。

先停止旧工作台和相机测试命令。把新版 `openarm-web-ros.zip` 复制到 Ubuntu 主文件夹。在终端 1 粘贴整块，以下路径对应本机这次测试，换插口后用 `ls -l /dev/v4l/by-path/*video-index0` 核对。

```bash
(
  set -e
  base=/dev/v4l/by-path/pci-0000:03:00.0-usb-0:
  right=${base}2:1.0-video-index0
  left=${base}4.1:1.0-video-index0
  head=${base}1:1.3-video-index0
  for device in "$right" "$left" "$head"; do
    test -c "$device" || { echo "找不到 $device"; exit 1; }
  done
  unzip -tq "$HOME/openarm-web-ros.zip"
  backup="$HOME/openarm-camera-backup-$(date +%Y%m%d-%H%M%S)"
  mkdir "$backup"
  cp -a "$HOME/openarm-web-ros" "$backup/"
  mkdir -p "$HOME/.config/openarm"
  config="$HOME/.config/openarm/cameras.env"
  if [ -f "$config" ]; then cp -a "$config" "$backup/"; fi
  unzip -oq "$HOME/openarm-web-ros.zip" -d "$HOME/openarm-web-ros"
  temp=$(mktemp "$HOME/.config/openarm/cameras.env.XXXXXX")
  trap 'rm -f -- "$temp"' EXIT
  printf 'export OPENARM_RIGHT_WRIST_CAMERA=%q\nexport OPENARM_LEFT_WRIST_CAMERA=%q\nexport OPENARM_HEAD_CAMERA=%q\n' "$right" "$left" "$head" > "$temp"
  cat >> "$temp" <<'EOF'
export OPENARM_HEAD_CAMERA_FORMAT=yuyv422
export OPENARM_HEAD_CAMERA_SIZE=640x480
export OPENARM_HEAD_CAMERA_FPS=15
EOF
  mv -- "$temp" "$config"
  echo "三路相机配置已保存，备份：$backup"
)
```

看到配置已保存后，在终端 1 启动仿真工作台。

```bash
ip -br -4 addr
read -r -p '输入虚拟机 IPv4（不带 /24）：' vm_ip
bash "$HOME/openarm-web-ros/start-linux.sh" start --listen "$vm_ip"
```

在 Ubuntu 或 Windows 浏览器打开终端打印的 `WEBXR_WORKBENCH_URL`。在“观察视角”依次遮挡三个镜头，看到右腕、左腕及头部卡片都对应正确，就通过三路网页预览。RealSense 使用彩色节点，画面显示在“头部相机”卡片。若任一路掉线，查看终端的 FFmpeg 报错，再按第 3 节测取流。回退见第 6 节。
