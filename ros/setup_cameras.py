"""Bind two wrist cameras and a RealSense color stream on the Ubuntu platform."""

import argparse
from dataclasses import dataclass
from datetime import datetime
import os
from pathlib import Path
import re
import shlex
import shutil
import subprocess
import tempfile
import time
from typing import Optional


@dataclass(frozen=True)
class Mode:
    fourcc: str
    input_format: str
    size: str
    fps: Optional[int] = None

    def supported(self, details):
        matching_format = matching_size = False
        for line in details.splitlines():
            line = line.strip()
            fmt = re.match(r"\[\d+\]: '([^']+)'", line)
            if fmt:
                matching_format = fmt[1] == self.fourcc
                matching_size = False
            elif line.startswith('Size:'):
                matching_size = matching_format and line == 'Size: Discrete ' + self.size
                if matching_size and self.fps is None:
                    return True
            elif matching_size:
                rate = re.search(r'\(([\d.]+) fps\)', line)
                if rate and float(rate[1]) == self.fps:
                    return True
        return False

    def input_args(self, device):
        args = ['-input_format', self.input_format, '-video_size', self.size]
        if self.fps is not None:
            args.extend(['-framerate', str(self.fps)])
        return args + ['-i', str(device)]


WRIST = Mode('MJPG', 'mjpeg', '800x600')
COLOR = Mode('YUYV', 'yuyv422', '640x480', 15)
CAMERAS = (
    ('右腕', 'OPENARM_RIGHT_WRIST_CAMERA', WRIST, 0),
    ('左腕', 'OPENARM_LEFT_WRIST_CAMERA', WRIST, 1),
    ('RealSense 俯视', 'OPENARM_HEAD_CAMERA', COLOR, 2),
)


def capture_paths():
    return {p for p in Path('/dev/v4l/by-path').glob('*video-index0') if p.is_char_device()}


def formats(device):
    result = subprocess.run(['v4l2-ctl', '-d', str(device), '--list-formats-ext'],
                            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
                            env=dict(os.environ, LC_ALL='C'), timeout=5)
    return result.stdout if result.returncode == 0 else ''


def pick_camera(label, mode):
    input('请先拔下{}的 USB 线，其他相机可以保留。准备好后按回车：'.format(label))
    before = capture_paths()
    input('请插入{}，等系统识别后按回车：'.format(label))
    deadline = time.monotonic() + 5
    while True:
        new = sorted(capture_paths() - before)
        matching = [p for p in new if mode.supported(formats(p))]
        if len(matching) == 1:
            selected = matching[0]
            print('已识别 {}：{} → {}'.format(label, selected, selected.resolve()), flush=True)
            return selected
        if len(matching) > 1 or time.monotonic() >= deadline:
            break
        time.sleep(0.5)
    if new:
        print('本次新增节点：' + '、'.join(str(p.resolve()) for p in new))
    raise ValueError('无法唯一识别{}的 {} {}。请一次只插一台，运行 --list 核对后重试。'
                     .format(label, mode.fourcc, mode.size))


def test_streams(paths):
    logs = Path(tempfile.mkdtemp(prefix='openarm-cameras-'))
    print('正在测试本次选中的 {} 路相机，约 20 秒。日志：{}'.format(len(paths), logs), flush=True)
    processes = []
    try:
        for index, (label, variable, mode, delay) in enumerate(CAMERAS):
            if variable not in paths:
                continue
            if processes:
                time.sleep(delay)
            device = paths[variable]
            log = logs / '{}.log'.format(index + 1)
            args = ['ffmpeg', '-nostdin', '-hide_banner', '-loglevel', 'error', '-nostats',
                    '-f', 'v4l2', *mode.input_args(device), '-t', '15',
                    '-progress', 'pipe:1', '-f', 'null', '-']
            with log.open('wb') as output:
                process = subprocess.Popen(args, stdout=output, stderr=subprocess.STDOUT)
            processes.append((label, process, log))

        passed = True
        deadline = time.monotonic() + 25
        for label, process, log in processes:
            try:
                code = process.wait(timeout=max(0, deadline - time.monotonic()))
            except subprocess.TimeoutExpired:
                code = 124
            contents = log.read_text(encoding='utf-8', errors='replace')
            frames = max((int(n) for n in re.findall(r'^frame=\s*(\d+)', contents, re.M)), default=0)
            print('{}：退出码 {}，收到 {} 帧'.format(label, code, frames))
            if code or not frames:
                passed = False
                print('\n'.join(contents.splitlines()[-4:]))
            elif re.search(r'error|invalid data|corrupt', contents, re.I):
                print('  有取流或解码警告，请查看 {}'.format(log))
        return passed
    finally:
        for _, process, _ in processes:
            if process.poll() is None:
                process.terminate()
        for _, process, _ in processes:
            try:
                process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()


def configure(config):
    input('请先停止工作台。接下来按右腕、左腕、RealSense 的顺序配置，每路都可以跳过。准备好后回车：')
    paths = {}
    for label, variable, mode, _ in CAMERAS:
        while True:
            choice = input('{}：按回车配置，输入 s 跳过：'.format(label)).strip().lower()
            if choice in ('', 's'):
                break
            print('请输入 s 跳过，或直接按回车配置。')
        if choice == 's':
            print('已跳过{}。'.format(label))
            continue
        paths[variable] = pick_camera(label, mode)

    if not paths:
        print('全部跳过，原相机配置已保留。')
        return 0
    if not test_streams(paths):
        print('本次取流测试未通过，原相机配置已保留。')
        return 1

    config.parent.mkdir(parents=True, exist_ok=True)
    lines = []
    if config.exists():
        fields = {key + suffix for key in paths for suffix in ('', '_FORMAT', '_SIZE', '_FPS')}
        for line in config.read_text(encoding='utf-8').splitlines():
            assignment = re.match(r'^\s*(?:export\s+)?([A-Za-z_][A-Za-z0-9_]*)=', line)
            if not assignment or assignment[1] not in fields:
                lines.append(line)
        backup = config.with_name('cameras.env.before-' + datetime.now().strftime('%Y%m%d-%H%M%S-%f'))
        shutil.copy2(config, backup)
        print('原相机配置备份：{}'.format(backup))
    for _, variable, mode, _ in CAMERAS:
        if variable not in paths:
            continue
        lines.extend([
            'export {}={}'.format(variable, shlex.quote(str(paths[variable]))),
            'export {}_FORMAT={}'.format(variable, mode.input_format),
            'export {}_SIZE={}'.format(variable, mode.size),
            'export {}_FPS={}'.format(variable, mode.fps or "''"),
        ])
    with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', dir=str(config.parent),
                                     prefix='cameras.env.', delete=False) as file:
        temp = Path(file.name)
        file.write('\n'.join(lines) + '\n')
    try:
        temp.replace(config)
    finally:
        if temp.exists():
            temp.unlink()
    print('本次 {} 路测试通过，已保存：{}'.format(len(paths), config))
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--list', action='store_true', help='检查相机节点和支持的预览模式')
    args = parser.parse_args()
    commands = ['v4l2-ctl'] if args.list else ['v4l2-ctl', 'ffmpeg']
    if any(not shutil.which(command) for command in commands):
        parser.exit(1, '请先运行 sudo apt install -y ffmpeg v4l-utils\n')
    try:
        if args.list:
            paths = sorted(capture_paths())
            if not paths:
                print('未找到 USB 相机采集节点。')
            for device in paths:
                details = formats(device)
                modes = [name for name, mode in [('腕部 MJPG 800×600', WRIST),
                                                  ('彩色 YUYV 640×480 15 fps', COLOR)]
                         if mode.supported(details)]
                print('{} → {} | {}'.format(device, device.resolve(), '、'.join(modes) or '其他模式'))
            return 0 if paths else 1
        return configure(Path.home() / '.config/openarm/cameras.env')
    except (OSError, ValueError, subprocess.SubprocessError) as error:
        parser.exit(1, '相机配置失败：{}\n'.format(error))
    except (KeyboardInterrupt, EOFError):
        parser.exit(1, '\n已结束配置。\n')


if __name__ == '__main__':
    raise SystemExit(main())
