"""Stream one committed OpenArm batch and the portable training commands."""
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
        for source in TRAINING.iterdir():
            if source.suffix in ('.py', '.md') and source.is_file() and not source.is_symlink():
                archive.write(source, 'training/' + source.name)
