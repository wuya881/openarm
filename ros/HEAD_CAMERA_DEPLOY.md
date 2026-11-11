# 算控平台 USB 摄像头部署（原生 Ubuntu）

适用：平台原有绿色 VR 工作台已经跑通；Ubuntu 和 Quest 连接同一个可互通的 Wi-Fi。增加右腕、左腕两路 800×600 MJPEG 预览，第三路头部相机稍后配置。入口仍为 https://平台IP:8447/real-preview/，不使用 Windows 热点中继。

这是实时预览：相机按自身支持的帧率取流，后端最多输出 5 张/秒，网页约每 400 ms 请求最新图片。本次没有接入 WebRTC 摄像头视频或训练数据录制，不会自动保存视频、动作或数据集。头显 VR 控制仍走原有链路。

## 1. 从 U 盘复制并升级（终端 1）

将 U 盘中的 openarm-web-ros.zip、openarm-launchers.zip 复制到 Ubuntu 的“主文件夹”。阅读 U 盘的 Ubuntu部署操作手册.txt 即可，不需要重装已跑通的 Dora、ROS 或前端包。

先通过原有关闭方式结束实机控制，再在旧工作台终端按 Ctrl+C；关闭占用相机的预览软件。下面只备份、升级文件和安装相机依赖，不会启动电机。

```bash
sudo apt update
sudo apt install -y ffmpeg v4l-utils unzip
(
  set -e
  test -d "$HOME/openarm-web-ros"
  test -f "$HOME/openarm-web-ros.zip"
  test -f "$HOME/openarm-launchers.zip"
  unzip -tq "$HOME/openarm-web-ros.zip"
  unzip -tq "$HOME/openarm-launchers.zip"
  backup="$HOME/openarm-camera-backup-$(date +%Y%m%d-%H%M%S)"
  mkdir "$backup"
  cp -a "$HOME/openarm-web-ros" "$backup/"
  if [ -d "$HOME/openarm-launchers" ]; then cp -a "$HOME/openarm-launchers" "$backup/"; fi
  if [ -f "$HOME/.config/openarm/cameras.env" ]; then cp -a "$HOME/.config/openarm/cameras.env" "$backup/"; fi
  unzip -oq "$HOME/openarm-web-ros.zip" -d "$HOME/openarm-web-ros"
  unzip -oq "$HOME/openarm-launchers.zip" -d "$HOME"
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

把下面整块粘贴到终端。提示时粘贴刚查到的完整路径，不要粘贴箭头后的内容。头部目前没有，直接回车。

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

## 3. 同时取流检查（终端 1，工作台仍保持关闭）

```bash
(
  source "$HOME/.config/openarm/cameras.env" || exit 1
  devices=("$OPENARM_RIGHT_WRIST_CAMERA" "$OPENARM_LEFT_WRIST_CAMERA")
  labels=(right left)
  if [ -n "$OPENARM_HEAD_CAMERA" ]; then devices+=("$OPENARM_HEAD_CAMERA"); labels+=(head); fi
  logs=$(mktemp -d /tmp/openarm-cameras.XXXXXX)
  pids=()
  for i in "${!devices[@]}"; do
    timeout 25s ffmpeg -nostdin -hide_banner -f v4l2 -input_format mjpeg -video_size 800x600 -i "${devices[$i]}" -t 10 -f null - > "$logs/${labels[$i]}.log" 2>&1 &
    pids+=("$!")
  done
  failed=0
  for i in "${!pids[@]}"; do
    if wait "${pids[$i]}"; then result=0; else result=$?; failed=1; fi
    printf '\n%s 相机退出码：%s\n' "${labels[$i]}" "$result"
    tail -n 4 "$logs/${labels[$i]}.log"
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

此命令启动工作台和虚拟控制，不启动实机；实机继续按原手册操作。需要 CAN 反馈时仍用原来验收通过的参数。既有快捷方式的 CAN 检查和实机启停方式不变，相机自动读取已保存的配置，也不会自动弹出网页。

仅需重新安装快捷方式时运行（手动启动不需要）：

```bash
bash "$HOME/openarm-launchers/install.sh"
```

## 5. 现场验收与关闭

1. “观察视角”中左右腕都有实时画面；依次遮挡镜头，确认左右未填反。头部未连接是当前预期状态。
2. 进入原有 VR 虚拟模式，检查头显、手柄和虚拟机械臂响应。看到相机画面不等于 VR 连接成功。
3. 连续运行至少 10 分钟，观察中断或手柄延迟；原生平台负载和 Wi-Fi 传输尚需现场验证。
4. 工作台终端 Ctrl+C 结束，后台相机进程随之关闭。重启自动读取相机配置。

原始最新图片路径是同一平台的 /camera/right-wrist.jpg、/camera/left-wrist.jpg；返回 503 表示未配置或当前没有新帧。训练所需视频、关节状态、动作及时间戳同步保存不在本次升级内，数据不会存到 U 盘或数据集目录。

## 6. 回退

停止工作台及实机控制。在 Ubuntu 文件管理器找到第 1 步打印的 openarm-camera-backup-时间 文件夹，把当前 ~/openarm-web-ros 改名保留，再把备份中的 openarm-web-ros 复制回主文件夹；如使用快捷方式，也同样恢复 openarm-launchers。

按 Ctrl+H 显示隐藏文件。若备份有 cameras.env，复制回 ~/.config/openarm/；否则把新增的 ~/.config/openarm/cameras.env 改名保留。随后沿用升级前的启动方式，不覆盖或重装已跑通的 Dora 配置。
