"""Use the official OpenArm exporter with the recorded arms."""
import argparse
import tempfile
from pathlib import Path


def convert(input_path, output_path, fps=10, train_split=.8):
    from openarm_dataset import Dataset
    from openarm_dataset.metadata import Metadata

    import yaml
    layout = yaml.safe_load((input_path / 'metadata.yaml').read_bytes())['frequencies']
    sides = set(layout['obs']['arms'])
    if (sides not in ({'right'}, {'right','left'}) or set(layout['action']['arms']) != sides or
            set(layout['cameras']) != {'ceiling'} | {'wrist_'+side for side in sides}):
        raise ValueError('Inconsistent arm and camera layout')
    components = ('right','left') if 'left' in sides else ('right',)

    class RecordedMetadata(Metadata):
        @property
        def equipment(self):
            equipment = super().equipment
            # The official exporter derives its columns from OpenArm's default
            # bimanual equipment. Select the recorded component in this view.
            equipment.embodiments['arms'].components = components
            return equipment

    metadata = RecordedMetadata(input_path / 'metadata.yaml')
    if not any(episode['success'] and episode.get('valid', True) for episode in metadata.episodes):
        raise ValueError('The input dataset has no successful episodes.')
    dataset = Dataset(input_path, meta=metadata)
    if output_path.exists():
        raise FileExistsError('Choose a new output directory')
    output_path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=str(output_path.parent)) as temp:
        staged = Path(temp) / 'dataset'
        dataset.write(staged, format='lerobot_v3.0', fps=fps, train_split=train_split,
                      smoothing_cutoff=0, success_only=True, state='qpos', valid_only=True)
        staged.rename(output_path)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('input', type=Path, help='OpenArm Dataset batch containing metadata.yaml')
    parser.add_argument('output', type=Path, help='New directory for LeRobotDataset v3.0')
    parser.add_argument('--fps', type=int, default=10)
    parser.add_argument('--train-split', type=float, default=.8)
    args = parser.parse_args()
    if not (args.input / 'metadata.yaml').is_file():
        parser.error('input must be the dataset batch directory containing metadata.yaml')
    if args.output.exists():
        parser.error('output already exists, specify a new directory')
    convert(args.input, args.output, fps=args.fps, train_split=args.train_split)


if __name__ == '__main__':
    main()
