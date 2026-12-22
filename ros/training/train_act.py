"""Train a local ACT checkpoint from a single or dual arm LeRobot v3 dataset."""
import argparse
import json
from pathlib import Path
import re
import subprocess
import sys

from .tasks import BASKET, TASKS, task_prompts


def split_episodes(info):
    count = info['total_episodes']
    splits = info['splits']

    def indices(key):
        match = re.fullmatch(r'([0-9]+):([0-9]+)', splits[key])
        if not match:
            raise ValueError('Invalid split: ' + key)
        first, end = map(int, match.groups())
        if not 0 <= first < end <= count:
            raise ValueError('Empty or out-of-range split: ' + key)
        return list(range(first, end))

    train = indices('train')
    validation = indices('val') if 'val' in splits else []
    if set(train).intersection(validation):
        raise ValueError('Training and validation episodes overlap')
    return train, validation


def dataset_details(root):
    import pyarrow.parquet as parquet

    info = json.loads((root / 'meta/info.json').read_text(encoding='utf-8'))
    if info['codebase_version'] != 'v3.0' or info['fps'] != 10 or info['total_frames'] <= 0:
        raise ValueError('Expected a nonempty 10 Hz LeRobot v3.0 dataset')
    dual = info['features']['action']['shape'] == [16]
    sides = ('right', 'left') if dual else ('right',)
    names = [side+'_'+suffix for side in sides for suffix in
             ['joint{}.pos'.format(i) for i in range(1, 8)] + ['gripper.pos']]
    if dual != ('observation.images.wrist_left' in info['features']):
        raise ValueError('Left wrist and arm layout mismatch')
    for key in ['observation.state', 'action']:
        feature = info['features'][key]
        if feature['shape'] != [len(names)] or feature['names'] != names:
            raise ValueError('Unexpected joint order or shape: ' + key)
    for camera in ['ceiling'] + ['wrist_'+side for side in sides]:
        key = 'observation.images.' + camera
        if info['features'][key]['dtype'] != 'video' or not any((root / 'videos' / key).glob('*/*.mp4')):
            raise ValueError('Missing camera video: ' + key)
    for pattern in ['meta/stats.json', 'data/*/*.parquet', 'meta/episodes/*/*.parquet']:
        if not any(root.glob(pattern)):
            raise ValueError('Missing dataset file: ' + pattern)
    prompts = set(parquet.read_table(root / 'meta/tasks.parquet', columns=['task'])['task'].to_pylist())
    if not prompts:
        raise ValueError('No task labels')
    for task in TASKS:
        expected = {item['prompt'] for item in task_prompts(task)}
        if task == BASKET:
            expected.add('Put the apple model into the basket.')
        if prompts <= expected:
            train, validation = split_episodes(info)
            return task, train, validation
    raise ValueError('Mixed or unsupported task labels')


def training_command(root, output, steps, batch_size, device, smoke):
    task, train, validation = dataset_details(root)
    print('Task: {} | training: {} | validation: {}'.format(task, len(train), len(validation)), flush=True)
    if output.exists():
        raise ValueError('Output already exists. Choose a new run directory.')
    if steps < 1 or batch_size < 1:
        raise ValueError('Steps and batch size must be positive')
    command = [sys.executable, '-m', 'lerobot.scripts.lerobot_train',
               '--dataset.repo_id=local/openarm-' + task,
               '--dataset.root=' + str(root.resolve()),
               '--dataset.episodes=' + json.dumps(train, separators=(',', ':')),
               '--dataset.video_backend=pyav', '--policy.type=act', '--policy.device=' + device,
               '--policy.push_to_hub=false', '--wandb.enable=false', '--num_workers=0',
               '--steps=' + str(steps), '--batch_size=' + str(batch_size),
               '--save_freq=' + str(min(steps, 1000)), '--log_freq=' + str(min(steps, 50)),
               '--output_dir=' + str(output.resolve())]
    if smoke:
        command.extend(['--policy.pretrained_backbone_weights=null', '--policy.chunk_size=10',
                        '--policy.n_action_steps=10', '--policy.dim_model=128', '--policy.n_heads=4',
                        '--policy.dim_feedforward=512', '--policy.n_encoder_layers=2',
                        '--policy.n_vae_encoder_layers=2'])
    return command


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('dataset', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--steps', type=int, default=1000)
    parser.add_argument('--batch-size', type=int, default=4)
    parser.add_argument('--device', choices=['cpu', 'cuda'], default='cuda')
    parser.add_argument('--smoke', action='store_true', help='Use a small ACT with a random backbone')
    parser.add_argument('--dry-run', action='store_true', help='Check data and print arguments only')
    args = parser.parse_args()
    try:
        command = training_command(args.dataset, args.output, args.steps, args.batch_size,
                                   args.device, args.smoke)
    except (ImportError, KeyError, OSError, ValueError, TypeError) as error:
        parser.error(str(error))
    if args.dry_run:
        print(json.dumps(command, ensure_ascii=False))
    else:
        sys.exit(subprocess.call(command))


if __name__ == '__main__':
    main()
