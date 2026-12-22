"""Portable, data-only ACT archives. The workbench never executes their contents."""
import hashlib
import json
import math
from pathlib import Path
import re
import tempfile
from threading import Lock
from zipfile import BadZipFile, ZipFile, ZIP_STORED

from .tasks import TASKS

LIMIT = 768 * 1024 * 1024
REQUIRED = {'config.json', 'train_config.json', 'model.safetensors',
            'policy_preprocessor.json', 'policy_postprocessor.json', 'evaluation.json'}
OPTIONAL = re.compile(r'policy_(pre|post)processor_step_[0-9]+_[a-z_]+[.]safetensors')


def write_bundle(checkpoint, target, report):
    sources = [path for path in checkpoint.iterdir() if path.name in REQUIRED - {'evaluation.json'}
               or OPTIONAL.fullmatch(path.name)]
    if not REQUIRED - {'evaluation.json'} <= {path.name for path in sources}:
        raise ValueError('Incomplete ACT checkpoint')
    with ZipFile(target, 'x', allowZip64=True) as archive:
        for source in sources:
            archive.write(source, source.name)
        archive.writestr('evaluation.json', json.dumps(report, allow_nan=False))


def inspect(path):
    with ZipFile(path) as archive:
        names = set(archive.namelist())
        if (len(names) != len(archive.infolist()) or len(names) > 16 or not REQUIRED <= names
                or any(not OPTIONAL.fullmatch(n) for n in names - REQUIRED)
                or any(item.compress_type != ZIP_STORED or item.flag_bits & 1 or not item.file_size
                       or (item.filename.endswith('.json') and item.file_size > 2_000_000)
                       for item in archive.infolist())):
            raise ValueError('请选择离线验证生成的完整 ACT 模型包')
        report = json.loads(archive.read('evaluation.json'))
        config = json.loads(archive.read('config.json'))
        repo = json.loads(archive.read('train_config.json'))['dataset']['repo_id']
        task = report['task']
        inputs = config['input_features']
        dual = 'observation.images.wrist_left' in inputs
        width = 16 if dual else 8
        cameras = ('ceiling','wrist_right','wrist_left') if dual else ('ceiling','wrist_right')
        if (task not in TASKS or repo != 'local/openarm-' + task or config['type'] != 'act'
                or inputs['observation.state']['shape'] != [width] or config['output_features']['action']['shape'] != [width]
                or any(inputs['observation.images.' + cam]['shape'][0] != 3 for cam in cameras)):
            raise ValueError('模型任务或机械臂输入输出不匹配')
        for key in ('frames', 'episodes'):
            if type(report[key]) is not int or report[key] < 1:
                raise ValueError('无有效验证轮次')
        for key in ('arm_mae_rad', 'gripper_mae_rad'):
            if not math.isfinite(report[key]) or report[key] < 0:
                raise ValueError('验证误差异常')
        if (len(report['trace']) > 500 or any(len(row) != 2*width or not all(map(math.isfinite, row))
                                              for row in report['trace'])):
            raise ValueError('验证曲线异常')
        if archive.testzip():
            raise ValueError('文件校验失败')
        report['width'] = width
        return {k: report[k] for k in ('width', 'task', 'frames', 'episodes', 'arm_mae_rad', 'gripper_mae_rad', 'trace')}


class ModelLibrary:
    def __init__(self, root):
        self.root = root
        self.lock = Lock()

    def install(self, stream, size):
        if not 0 < size <= LIMIT:
            raise ValueError('模型包必须小于等于 768 MiB')
        if not self.lock.acquire(False):
            raise ValueError('正在导入其他模型，请稍后重试')
        try:
            self.root.mkdir(mode=0o700, parents=True, exist_ok=True)
            with tempfile.TemporaryDirectory(dir=str(self.root)) as tmp:
                folder = Path(tmp) / 'version'
                folder.mkdir()
                path = folder / 'model.zip'
                digest = hashlib.sha256()
                with path.open('wb') as output:
                    while size:
                        chunk = stream.read(min(size, 1024*1024))
                        if not chunk:
                            raise ValueError('模型上传中断')
                        output.write(chunk)
                        digest.update(chunk)
                        size -= len(chunk)
                try:
                    report = inspect(path)
                except (BadZipFile, LookupError, TypeError, OverflowError, RecursionError, RuntimeError, ValueError) as e:
                    raise ValueError('模型包无效，请使用 training.evaluate 生成的 ZIP') from e
                version = digest.hexdigest()[:16]
                directory = self.root / report['task']
                directory.mkdir(exist_ok=True)
                target = directory / version
                if not target.exists():
                    (folder/'report.json').write_text(json.dumps(report, allow_nan=False), encoding='utf-8')
                    folder.rename(target)
                return version
        finally:
            self.lock.release()

    def versions(self, task):
        if task not in TASKS:
            raise ValueError('未知任务')
        items = []
        for path in (self.root/task).glob('*/report.json'):
            version = path.parent.name
            if (re.fullmatch('[a-f0-9]{16}', version) and (path.parent/'model.zip').is_file()
                    and not path.parent.is_symlink()):
                items.append(dict(json.loads(path.read_text(encoding='utf-8')),
                                  version=version, created=path.stat().st_mtime))
        return sorted(items, key=lambda item: item['created'], reverse=True)

    def selected(self, task):
        if task not in TASKS:
            return None
        folder = self.root/task
        try:
            version = (folder/'selected').read_text(encoding='ascii')
            if (re.fullmatch('[a-f0-9]{16}', version) and (folder/version/'model.zip').is_file()
                    and (folder/version/'report.json').is_file()):
                return version
        except (OSError, UnicodeError):
            pass
        return None

    def select(self, task, version):
        with self.lock:
            if version not in [item['version'] for item in self.versions(task)]:
                raise ValueError('未找到此任务的模型版本')
            folder = self.root/task
            pending = folder/'selected.tmp'
            pending.write_text(version, encoding='ascii')
            pending.replace(folder/'selected')
