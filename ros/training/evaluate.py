"""Check a local ACT checkpoint against held-out demonstrations, offline."""
import argparse
import json
from pathlib import Path

from .train_act import dataset_details
from .bundle import write_bundle


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('dataset', type=Path)
    parser.add_argument('checkpoint', type=Path, help='Path to pretrained_model')
    parser.add_argument('--bundle', type=Path, help='New ZIP for offline review in the workbench')
    args = parser.parse_args()
    task, train, validation = dataset_details(args.dataset)
    width = json.loads((args.dataset/'meta/info.json').read_text())['features']['action']['shape'][0]
    config = json.loads((args.checkpoint / 'train_config.json').read_text(encoding='utf-8'))
    if not validation:
        parser.error('No validation episodes. Convert more successful demonstrations.')
    if (config['dataset']['repo_id'] != 'local/openarm-' + task or
            config['dataset']['episodes'] != train):
        parser.error('Checkpoint task or training split differs from this dataset.')

    import torch
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    from lerobot.policies.act.modeling_act import ACTPolicy
    from lerobot.policies.factory import make_pre_post_processors

    data = LeRobotDataset(config['dataset']['repo_id'], root=args.dataset, video_backend='pyav')
    policy = ACTPolicy.from_pretrained(args.checkpoint, local_files_only=True)
    policy.eval()
    preprocess, postprocess = make_pre_post_processors(policy.config, str(args.checkpoint))
    errors = []
    trace = []
    with torch.inference_mode():
        for index in validation:
            episode = data.meta.episodes[index]
            policy.reset()
            for frame in range(episode['dataset_from_index'], episode['dataset_to_index']):
                row = data[frame]
                obs = {key: row[key] for key in policy.config.input_features}
                prediction = postprocess(policy.select_action(preprocess(obs))).cpu().reshape(-1)
                if prediction.shape != (width,) or not torch.isfinite(prediction).all():
                    raise ValueError('Wrong action size or non-finite values')
                errors.append((prediction - row['action'].cpu()).abs())
                if index == validation[0] and len(trace) < 500:
                    trace.append(row['action'].cpu().reshape(-1).tolist() + prediction.tolist())
    if not errors:
        raise ValueError('No validation frames')
    mae = torch.stack(errors).mean(dim=0).reshape(-1, 8)
    report = {'task': task, 'episodes': len(validation), 'frames': len(errors),
              'arm_mae_rad': mae[:, :7].mean().item(), 'gripper_mae_rad': mae[:, 7].mean().item()}
    print(json.dumps(report, allow_nan=False))
    if args.bundle:
        write_bundle(args.checkpoint, args.bundle, dict(report, trace=trace))


if __name__ == '__main__':
    main()
