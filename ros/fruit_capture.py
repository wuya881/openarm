"""Record one demonstration at a time across independent task datasets."""
import json
from pathlib import Path
import re
import shutil
from threading import Event, Lock, Thread
import time
from uuid import uuid4

from capture_quality import review_episode
from openarm_capture_dataset import CAMERA_NAMES, OfficialCaptureDataset
from training.tasks import BASKET, POUR, PROPS, TASKS, task_prompts


INPUT_NAMES = {'overhead': '俯视相机', 'wrist_right': '右腕相机',
               'state': '右臂反馈', 'action': '右臂已下发动作'}
SAMPLE_HZ = 10
MAX_AGE_NS = {'overhead': 250_000_000, 'wrist_right': 250_000_000,
              'state': 250_000_000, 'action': 500_000_000}
DUAL_NAMES = dict(INPUT_NAMES, wrist_left='左腕相机', state_left='左臂反馈', action_left='左臂已下发动作')
DUAL_AGE = dict(MAX_AGE_NS, wrist_left=250_000_000, state_left=250_000_000, action_left=500_000_000)
MIN_DISK_BYTES = 128 * 1024 * 1024


class CaptureError(Exception):
    pass


def capture_root():
    return Path.home() / 'openarm-data' / 'basket_place' / 'raw'


def write_json(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, allow_nan=False) + '\n', encoding='utf-8')


class FruitCapture:
    def __init__(self, root, sources, clock=time.time_ns, *, dora_ready=None, dual=False):
        self.dual = dual
        self.names = DUAL_NAMES if dual else INPUT_NAMES
        self.ages = DUAL_AGE if dual else MAX_AGE_NS
        self.root = root.resolve()
        self.dataset_root = self.root.parent / 'openarm_dataset'
        parent = self.root.parent
        data_root = parent.parent if parent.name == BASKET else parent
        self.roots = {task: data_root / task / 'raw' for task in TASKS}
        self.roots[BASKET] = self.root
        self.datasets = {}
        self.recording = None
        self.sources = sources
        self.clock = clock
        self.dora_ready = dora_ready
        self.lock = Lock()
        self.active = None
        self.last = None
        self.stopped = Event()
        self.thread = None
        try:
            self.datasets = {
                task: OfficialCaptureDataset(self.dataset_path(task), task_prompts(task, dual), SAMPLE_HZ, dual)
                for task in TASKS
            }
        except ImportError as error:
            print('OPENARM_RECORDER_UNAVAILABLE: {}'.format(error), flush=True)
        saved = (self.read_episode(path) for task in TASKS for path in self.saved_folders(task))
        self.last = max(filter(None, saved),
                        key=lambda entry: entry.get('ended_ns', 0), default=None)

    def task_root(self, task):
        if not isinstance(task, str) or task not in self.roots:
            raise CaptureError('请选择有效的示教任务。')
        return self.roots[task]

    def dataset_path(self, task):
        return self.task_root(task).parent / 'openarm_dataset'

    @property
    def dataset(self):
        return self.datasets.get(self.active['task'] if self.active else BASKET)

    def __enter__(self):
        self.thread = Thread(target=self.run, name='openarm-fruit-capture', daemon=True)
        self.thread.start()
        return self

    def __exit__(self, *_):
        self.stopped.set()
        self.thread.join()
        with self.lock:
            if self.active:
                self.end('invalid', '工作台关闭')

    def run(self):
        while not self.stopped.wait(1 / SAMPLE_HZ):
            self.tick()

    def missing(self, sample, now):
        return [name for name, limit in self.ages.items()
                if name not in sample or not 0 <= now - sample[name][0] <= limit]

    def status(self):
        ready = self.dora_ready() if self.dora_ready is not None else None
        with self.lock:
            return self.snapshot(ready)

    def snapshot(self, ready=None):
        sample = self.sources()
        missing = self.missing(sample, self.clock())
        missing_labels = [self.names[name] for name in missing]
        if not missing and not sample.get('epoch'):
            missing_labels.append('示教会话')
        if ready is None:
            ready = not missing_labels
        elif not ready:
            missing_labels.insert(0, 'Dora 实机服务')
        if self.dataset is None:
            missing_labels.append('官方 Dora 录制器')
        return {'ready': ready and self.dataset is not None, 'missing': missing_labels,
                'active': dict(self.active) if self.active else None, 'last': self.last}

    def command(self, operation, payload):
        ready = self.dora_ready() if operation == 'start' and self.dora_ready is not None else None
        with self.lock:
            if operation == 'undo':
                self.undo_last(payload.get('id'))
                return self.snapshot(ready)
            if operation == 'start':
                self.start(payload.get('fruit'), ready, payload.get('task', BASKET))
                return self.snapshot(ready)
            else:
                if not self.active or payload.get('id') != self.active['id']:
                    raise CaptureError('此轮录制已结束或已切换，请查看当前状态。')
                if operation == 'stage':
                    if self.active['task'] != POUR or not self.active['samples']:
                        raise CaptureError('请先开始倒水递杯示教。')
                    stages = self.active.setdefault('stages', {})
                    sequence = ('抓杯', '倒水', '放回', '递杯')
                    if (len(stages) >= len(sequence) or sequence[len(stages)] != payload.get('stage')
                            or self.active['samples'] - 1 in stages.values()):
                        raise CaptureError('请按顺序标记不同阶段。')
                    stages[payload['stage']] = self.active['samples'] - 1
                elif operation == 'cancel':
                    shutil.rmtree(self.pending)
                    self.active = None
                    self.recording = None
                elif payload.get('outcome') in ('success', 'failure'):
                    if not self.active['samples']:
                        raise CaptureError('正在等待首个有效样本，请先完成示教或取消本轮。')
                    pending = self.sources()
                    now = self.clock()
                    if (self.missing(pending, now) or pending.get('epoch') != self.active['epoch'] or
                            not 0 <= now - self.last_valid_ns < MAX_AGE_NS['action'] or
                            any(pending[name][0] < self.last_sources[name] for name in self.names)):
                        self.end('invalid', '结束时采集信号中断')
                    else:
                        self.end(payload['outcome'], '操作者标记失败' if payload['outcome'] == 'failure' else '')
                else:
                    raise CaptureError('请选择成功保存或失败保存。')
        return self.status()

    def undo_last(self, uid):
        last = self.last
        if (self.active or not last or not last.get('saved') or uid != last.get('id')
                or not isinstance(uid, str) or not re.fullmatch('[a-f0-9]{32}', uid)):
            raise CaptureError('录制中或最近一轮已变化，请刷新后再试。')
        task = last.get('task', BASKET)
        folder = self.task_root(task) / uid
        removed = folder.with_name('.removed-' + uid)
        if folder.resolve() != folder or removed.exists() or self.read_episode(folder) != last:
            raise CaptureError('录制索引已变化，未删除。')
        batch = last.get('official_batch')
        if batch is not None:
            import yaml
            if not isinstance(batch, str) or not re.fullmatch('[a-f0-9]{32}', batch):
                raise CaptureError('批次编号异常，未删除。')
            metadata = self.dataset_path(task) / batch / 'metadata.yaml'
            if metadata.resolve() != metadata:
                raise CaptureError('批次路径异常，未删除。')
            # Keep the original files for recovery. Both raw ZIPs and future
            # recorder sessions use the atomically replaced episode list.
            original = metadata.read_bytes()
            try:
                data = yaml.safe_load(original)
                rows = data['episodes']
                remaining = [row for row in rows if row['id'] != last['official_episode']]
                if len(remaining) != len(rows)-1:
                    raise CaptureError('批次与录制编号不匹配，未删除。')
                data['episodes'] = remaining
                updated = yaml.safe_dump(data, sort_keys=False, allow_unicode=True)
            except (yaml.YAMLError, KeyError, TypeError) as error:
                raise CaptureError('批次索引损坏，未删除。') from error
            backup = folder / 'metadata.before-undo.yaml'
            if backup.is_symlink():
                raise CaptureError('备份路径异常。')
            backup.write_bytes(original)
            temp = metadata.with_name('.undo-' + uuid4().hex)
            temp.write_text(updated, encoding='utf8')
            temp.replace(metadata)
        try:
            folder.rename(removed)
        except OSError:
            if batch is not None:
                backup.replace(metadata)
            raise
        self.last = None

    @property
    def pending(self):
        return self.task_root(self.active['task']) / ('.' + self.active['id'] + '.partial')

    def start(self, prop, ready=None, task=BASKET):
        if self.active:
            raise CaptureError('已有一轮录制，请先结束。')
        root = self.task_root(task)
        if task == POUR:
            if prop is not None:
                raise CaptureError('倒水递杯请使用两只杯子。')
            task_index = 0
        elif not isinstance(prop, str) or prop not in PROPS:
            raise CaptureError('请选择道具。')
        else:
            task_index = tuple(PROPS).index(prop)
        if self.dataset is None:
            raise CaptureError('当前 Dora 环境缺少官方录制器，请检查安装。')
        if ready is False:
            raise CaptureError('请先启动 Dora，等待实机控制入口就绪。')
        sample = self.sources() if ready is None else None
        now = self.clock()
        if sample is not None and (not sample.get('epoch') or self.missing(sample, now)):
            raise CaptureError('请确认所需相机在线，并在 Quest 完成对齐。')
        root.mkdir(mode=0o700, parents=True, exist_ok=True)
        if shutil.disk_usage(root).free < MIN_DISK_BYTES:
            raise CaptureError('磁盘剩余空间不足 128 MiB。')
        episode_id = uuid4().hex
        pending = root / ('.' + episode_id + '.partial')
        pending.mkdir(mode=0o700)
        try:
            self.recording = self.datasets[task].begin(pending, task_index)
        except (OSError, TypeError, ValueError) as error:
            print('OPENARM_RECORDER_START_ERROR: {}'.format(error), flush=True)
            raise CaptureError('官方录制器无法创建本轮，请检查 Ubuntu 工作台终端。') from error
        self.active = {'id': episode_id, 'task': task, 'dual': self.dual, 'fruit': prop, 'epoch': None,
                       'started_ns': now, 'samples': 0}
        self.last_valid_ns = now
        self.last_sources = dict.fromkeys(self.names, now)

    def tick(self):
        with self.lock:
            if not self.active:
                return
            sample = self.sources()
            now = self.clock()
            missing = self.missing(sample, now)
            epoch = sample.get('epoch')
            waiting = not self.active['samples']
            if waiting and (missing or not epoch):
                return
            if not waiting and (missing or epoch != self.active['epoch']):
                reason = '、'.join(self.names[name] for name in missing) or '示教会话切换'
                self.end('invalid', reason + '，已结束录制')
                return
            if now <= self.last_valid_ns or any(sample[name][0] <= self.last_sources.get(name, 0)
                                                for name in self.names):
                if not waiting and (now - self.last_valid_ns >= 500_000_000 or now < self.last_valid_ns):
                    self.end('invalid', '采集信号未更新或时间回退')
                return
            try:
                if shutil.disk_usage(self.pending).free < MIN_DISK_BYTES:
                    self.end('invalid', '磁盘剩余空间不足 128 MiB')
                    return
                self.write_sample(now, sample)
                self.active['epoch'] = epoch
            except (OSError, TypeError, ValueError):
                self.end('invalid', '写入录制数据失败')

    def write_sample(self, now, sample):
        images = {}
        for camera in self.dataset.cameras:
            stamp, jpeg = sample[camera]
            name = '{}-{}.jpg'.format(camera, stamp)
            self.recording.image(camera, stamp, jpeg)
            images[camera] = {'timestamp_ns': stamp, 'file': name}
        row = {'timestamp_ns': now, 'images': images}
        for name in self.names.keys() - CAMERA_NAMES.keys():
            row[name] = {'timestamp_ns': sample[name][0], 'positions': sample[name][1]}
        with (self.pending / 'samples.jsonl').open('a', encoding='utf-8') as stream:
            stream.write(json.dumps(row, allow_nan=False) + '\n')
        self.recording.vectors(sample['state'], sample['action'])
        if self.dual:
            self.recording.vectors(sample['state_left'], sample['action_left'], 'left')
        self.active.setdefault('first_ns', now)
        self.active['duration_s'] = round((now-self.active['first_ns']) / 1e9, 2)
        self.active['samples'] += 1
        self.last_valid_ns = now
        self.last_sources = {name: sample[name][0] for name in self.names}

    def end(self, outcome, reason):
        if not self.active['samples']:
            outcome = 'invalid'
            reason = reason or '本轮没有收到完整样本'
        result = dict(self.active, outcome=outcome, reason=reason, ended_ns=self.clock(),
                      schema='openarm-dataset', saved=True, official_episode=self.recording.number,
                      joint_order=['J{}'.format(index) for index in range(1, 8)] + ['gripper_motor'],
                      units='rad', sample_hz=SAMPLE_HZ)
        pending = self.pending
        saved = pending.parent / result['id']
        published = False
        try:
            if outcome != 'invalid':
                self.recording.finish(outcome == 'success')
                result['official_batch'] = self.dataset.batch
            write_json(pending / 'episode.pending.json', result)
            pending.rename(saved)
            if outcome != 'invalid':
                self.recording.publish(saved)
                published = True
            (saved / 'episode.pending.json').replace(saved / 'episode.json')
        except (OSError, TypeError, ValueError) as error:
            print('OPENARM_RECORDER_FINISH_ERROR: {}'.format(error), flush=True)
            if published:
                recovered = self.read_episode(saved)
                if recovered is None:
                    result.update(reason='官方数据集已保存，网页回放索引保存失败。', saved=False)
            else:
                result.update(outcome='invalid', reason='保存失败。录制文件已保留供检查。', saved=False)
        self.active = None
        self.recording = None
        self.last = result

    def read_episode(self, folder):
        try:
            manifest = folder / 'episode.json'
            if manifest.is_file():
                return json.loads(manifest.read_text(encoding='utf-8'))
            # Recover replay if the official metadata was already committed
            # when the workbench stopped before renaming its replay manifest.
            journal = json.loads((folder / 'episode.pending.json').read_text(encoding='utf-8'))
            batch, number = journal.get('official_batch'), journal.get('official_episode')
            if journal.get('outcome') == 'invalid' and batch is None:
                return journal
            if not re.fullmatch('[0-9a-f]{32}', batch) or not re.fullmatch('[0-9]+', number):
                return None
            import yaml
            metadata = folder.parent.parent / 'openarm_dataset' / batch / 'metadata.yaml'
            try:
                episodes = yaml.safe_load(metadata.read_text(encoding='utf-8'))['episodes']
            except yaml.YAMLError:
                return None
            if any(entry.get('id') == number for entry in episodes):
                return journal
        except (OSError, ImportError, TypeError, ValueError, KeyError, AttributeError):
            pass
        return None

    def saved_folders(self, task=BASKET):
        root = self.task_root(task)
        if root.is_dir():
            yield from (path for path in root.iterdir() if re.fullmatch('[0-9a-f]{32}', path.name)
                        and not path.is_symlink() and path.is_dir())

    def directory(self, task=BASKET):
        episodes = []
        for folder in self.saved_folders(task):
            meta = self.read_episode(folder)
            if not isinstance(meta, dict):
                continue
            entry = {key: meta[key] for key in ('fruit', 'outcome', 'samples', 'sample_hz', 'saved', 'ended_ns',
                                                'official_batch', 'official_episode', 'stages', 'dual', 'duration_s')
                     if key in meta}
            entry['task'] = task
            entry['id'] = folder.name
            episodes.append(entry)
        episodes.sort(key=lambda entry: entry.get('ended_ns', 0), reverse=True)
        return {'raw_path': str(self.task_root(task)), 'dataset_path': str(self.dataset_path(task)),
                'episodes': episodes}

    def episode_folder(self, episode_id):
        for root in self.roots.values():
            folder = root / episode_id
            if folder.is_dir() and not folder.is_symlink():
                return folder
        return None

    def replay_path(self, episode_id, name):
        folder = self.episode_folder(episode_id)
        if folder is None:
            return None
        meta = self.read_episode(folder)
        return self.replay_file(folder, meta, name) if meta is not None else None

    def quality(self, episode_id):
        folder = self.episode_folder(episode_id)
        if folder is None:
            return None
        meta = self.read_episode(folder)
        if meta is None:
            return None
        return review_episode(folder / 'samples.jsonl', meta,
                              lambda name: self.replay_file(folder, meta, name),
                              DUAL_NAMES if meta.get('dual') else INPUT_NAMES,
                              DUAL_AGE if meta.get('dual') else MAX_AGE_NS, SAMPLE_HZ)

    def replay_file(self, folder, meta, name):
        try:
            if name == 'samples.jsonl' or meta.get('schema') != 'openarm-dataset':
                return folder / name
            camera, stamp = name[:-4].rsplit('-', 1)
            number = meta['official_episode']
            batch = meta.get('official_batch')
            if not re.fullmatch(r'[0-9]+', number) or not re.fullmatch(r'[0-9]+', stamp):
                return None
            if batch is not None and not re.fullmatch('[0-9a-f]{32}', batch):
                return None
            dataset = folder.parent.parent / 'openarm_dataset' / batch if batch else folder / 'dataset'
            return dataset / 'episodes' / number / 'cameras' / CAMERA_NAMES[camera] / (stamp + '.jpeg')
        except (OSError, KeyError, TypeError, ValueError, AttributeError):
            return None
