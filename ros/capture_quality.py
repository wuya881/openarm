"""Read-only quality checks for saved workbench demonstration episodes."""
import json
import re


def timestamp(value):
    return value if type(value) is int and value > 0 else None


def valid_positions(values):
    return (isinstance(values, list) and len(values) == 8 and
            all(type(value) in (int, float) and -float('inf') < value < float('inf')
                for value in values))


def valid_jpeg(path):
    if path is None:
        return False
    try:
        with path.open('rb') as image:
            if image.read(2) != b'\xff\xd8' or image.seek(-2, 2) < 2:
                return False
            return image.read(2) == b'\xff\xd9'
    except OSError:
        return False


def review_episode(samples, manifest, image_path, input_names, max_age_ns, sample_hz):
    issues = {}
    total = 0
    level = 'pass'

    def add(code, message, severity='fail', frame=None, seconds=None):
        nonlocal total, level
        total += 1
        if severity == 'fail' or level == 'pass':
            level = severity
        issue = issues.setdefault(code, {'code': code, 'message': message, 'severity': severity,
                                         'frame': frame, 'seconds': seconds, 'count': 0})
        issue['count'] += 1

    if manifest.get('outcome') == 'failure':
        add('outcome', '本轮被标记为失败')
    elif manifest.get('outcome') == 'invalid':
        add('outcome', manifest.get('reason') or '本轮录制无效')

    hz = manifest.get('sample_hz')
    if type(hz) not in (int, float) or not 0 < hz <= 1000:
        hz = sample_hz
    first = previous = None
    previous_sources = {}
    count = 0
    try:
        with samples.open(encoding='utf-8', errors='replace') as stream:
            for line in stream:
                if not line.strip():
                    continue
                frame = count
                count += 1
                seconds = frame / hz
                try:
                    row = json.loads(line)
                except (ValueError, RecursionError):
                    row = None
                if not isinstance(row, dict):
                    add('row', '样本无法读取', frame=frame, seconds=seconds)
                    continue

                stamp = timestamp(row.get('timestamp_ns'))
                if stamp is not None:
                    if first is None:
                        first = stamp
                    seconds = max(0, stamp - first) / 1_000_000_000
                if stamp is None or (previous is not None and stamp <= previous):
                    add('timestamp', '样本时间戳无效或未递增', frame=frame, seconds=seconds)
                elif previous is not None and stamp - previous > 2_000_000_000 / hz:
                    add('gap', '采样间隔超过两个采样周期', 'warn', frame, seconds)
                if stamp is not None:
                    previous = stamp

                images = row.get('images')
                for name, label in input_names.items():
                    camera = name in ('overhead', 'wrist_right', 'wrist_left')
                    item = (images.get(name) if isinstance(images, dict) else None) if camera else row.get(name)
                    item = item if isinstance(item, dict) else {}
                    source = timestamp(item.get('timestamp_ns'))
                    if (source is None or source <= previous_sources.get(name, 0) or
                            (stamp is not None and not 0 <= stamp - source <= max_age_ns[name])):
                        add('source_' + name, label + '时间戳异常', frame=frame, seconds=seconds)
                    if source is not None:
                        previous_sources[name] = source
                    if camera:
                        filename = item.get('file')
                        if (not isinstance(filename, str) or filename != f'{name}-{source}.jpg' or
                                not re.fullmatch(r'(?:overhead|wrist_right|wrist_left)-[0-9]{6,}\.jpg', filename) or
                                not valid_jpeg(image_path(filename))):
                            add('image_' + name, label + '画面缺失或 JPEG 不完整', frame=frame, seconds=seconds)
                    elif not valid_positions(item.get('positions')):
                        add('positions_' + name, label + '应包含 8 个有效数值', frame=frame, seconds=seconds)
    except OSError:
        add('samples', '样本文件缺失或无法访问')

    if not count and 'samples' not in issues:
        add('samples', '没有可检查的样本')
    if manifest.get('samples') != count:
        add('count', f'录制清单与样本文件数量不一致（实际 {count} 条）')
    return {'status': level, 'samples': count, 'issue_count': total, 'issues': list(issues.values())}
