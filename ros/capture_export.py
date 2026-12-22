"""Stream one committed OpenArm batch and the portable training commands."""
import json
import math
from pathlib import Path
import re
from zipfile import ZipFile

TRAINING = Path(__file__).parent / 'training'


def export_batch(stream, root, batch):
    import yaml

    if not re.fullmatch('[0-9a-f]{32}', batch):
        raise ValueError('Invalid batch id')
    folder = root / batch
    metadata = folder / 'metadata.yaml'
    if folder.is_symlink() or metadata.is_symlink():
        raise ValueError('Invalid batch path')
    # The recorder publishes complete episode folders first, then atomically
    # replaces metadata. This snapshot stays consistent during the next save.
    content = metadata.read_bytes()
    episodes = yaml.safe_load(content)['episodes']
    with ZipFile(stream, 'w', allowZip64=True) as archive:
        archive.writestr('batch/metadata.yaml', content)
        for episode in episodes:
            number = str(episode['id'])
            if not re.fullmatch('[0-9]+', number):
                raise ValueError('Invalid episode number')
            directory = folder / 'episodes' / number
            if not directory.is_dir() or directory.resolve() != directory:
                raise ValueError('Invalid episode directory')
            for entry in directory.rglob('*'):
                if entry.is_file() and entry.resolve() == entry:
                    archive.write(entry, 'batch/' + entry.relative_to(folder).as_posix())
        add_tools(archive)


def add_tools(archive):
    for source in TRAINING.iterdir():
        if source.suffix in ('.py', '.md') and source.is_file() and not source.is_symlink():
            archive.write(source, 'training/' + source.name)


def inspect_files(directory, samples, dual=False):
    import pyarrow.parquet as pq
    import av

    files = []
    sides = ('right', 'left') if dual else ('right',)
    for kind, side in ((k, s) for k in ('obs', 'action') for s in sides):
        path = directory / kind / 'arms' / side / 'state.parquet'
        if path.resolve() != path:
            raise ValueError('数据路径异常')
        table = pq.read_table(path, columns=['timestamp', 'qpos'])
        stamps = table['timestamp'].cast('int64').to_pylist()
        if (len(stamps) != samples or any(b <= a for a, b in zip(stamps, stamps[1:])) or
                any(len(row) != 8 or not all(map(math.isfinite, row)) for row in table['qpos'].to_pylist())):
            raise ValueError('关节数据异常')
        files.append(path)
    sizes = []
    for camera in ['ceiling'] + ['wrist_'+side for side in sides]:
        paths = sorted((directory / 'cameras' / camera).glob('*.jpeg'))
        if len(paths) != samples:
            raise ValueError('画面数量异常')
        dimensions = set()
        decoder = av.CodecContext.create('mjpeg', 'r')
        decoder.options = {'err_detect': 'explode'}
        for path in paths:
            if path.resolve() != path or not path.stem.isdigit():
                raise ValueError('画面路径异常')
            try:
                frame, = decoder.decode(av.Packet(path.read_bytes()))
            except (av.error.FFmpegError, ValueError) as error:
                raise ValueError('画面无法解码') from error
            dimensions.add((frame.width, frame.height))
        if len(dimensions) != 1:
            raise ValueError('画面尺寸变化')
        sizes.append(dimensions.pop())
        files.extend(paths)
    return sizes, files


def audited_export(capture, task, stream=None, dual=None):
    """Snapshot one task, keep intact source batches and reindex only the ZIP."""
    import yaml
    from training.tasks import task_prompts

    if dual is None:
        dual = capture.dual
    root = capture.dataset_path(task)
    rows = capture.directory(task)['episodes']
    results, batches, accepted = {}, {}, []
    signature = None
    for row in reversed(rows):
        uid = row['id']
        if bool(row.get('dual')) != dual:
            results[uid] = {'status': 'skip', 'reason': '其他采集模式'}
            continue
        if row.get('outcome') != 'success' or not row.get('official_batch'):
            results[uid] = {'status': 'skip', 'reason': '未成功或无官方数据'}
            continue
        try:
            report = capture.quality(uid)
            if report['status'] != 'pass':
                results[uid] = {'status': report['status'], 'reason': report['issues'][0]['message']}
                continue
            batch = row['official_batch']
            number = row['official_episode']
            folder = root / batch
            metadata = folder / 'metadata.yaml'
            if (not re.fullmatch('[a-f0-9]{32}', batch) or not re.fullmatch('[0-9]+', number)
                    or metadata.resolve() != metadata):
                raise ValueError('批次路径异常')
            if batch not in batches:
                data = yaml.safe_load(metadata.read_bytes())
                entries = {entry['id']: entry for entry in data.pop('episodes')}
                batches[batch] = data, entries
            data, entries = batches[batch]
            entry = entries[number]
            if (not entry['success'] or not entry.get('valid', True) or
                    data['tasks'] != task_prompts(task, dual) or not 0 <= entry['task_index'] < len(data['tasks'])):
                raise ValueError('任务标签或保存状态不匹配')
            directory = folder / 'episodes' / number
            sizes, files = inspect_files(directory, report['samples'], dual)
            if signature is None:
                signature = data, sizes
            if signature != (data, sizes):
                raise ValueError('相机尺寸或批次配置与首轮不同')
            accepted.append((directory, files, entry, batch, uid))
            results[uid] = {'status': 'pass', 'reason': '可训练'}
        except ImportError:
            raise
        except (OSError, TypeError, ValueError, KeyError, AttributeError, yaml.YAMLError) as error:
            results[uid] = {'status': 'fail', 'reason': str(error) if type(error) is ValueError else '数据缺失或损坏'}
    report = {'eligible': len(accepted), 'results': results}
    if stream is None:
        return report
    if not accepted:
        raise ValueError('当前任务没有通过质检的成功示教')
    merged = dict(signature[0], episodes=[])
    sources = []
    with ZipFile(stream, 'w', allowZip64=True) as archive:
        for index, (directory, files, entry, batch, uid) in enumerate(accepted):
            merged['episodes'].append(dict(entry, id=str(index)))
            meta = capture.read_episode(capture.episode_folder(uid))
            sources.append({'id': str(index), 'batch': batch, 'source': entry['id'], 'recording': uid,
                            'stages': meta.get('stages', {})})
            for path in files:
                archive.write(path, 'batch/episodes/{}/{}'.format(index, path.relative_to(directory).as_posix()))
        archive.writestr('batch/metadata.yaml', yaml.safe_dump(merged, allow_unicode=True))
        archive.writestr('sources.json', json.dumps(sources, indent=2))
        add_tools(archive)
    return report
