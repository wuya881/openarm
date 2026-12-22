"""Connect the workbench's arm samples to the stock Dora dataset writer."""
import shutil
from uuid import uuid4


CAMERA_NAMES = {'overhead': 'ceiling', 'wrist_right': 'wrist_right', 'wrist_left': 'wrist_left'}


class OfficialCaptureDataset:
    def __init__(self, root, tasks, sample_hz, dual=False):
        self.sides = ('right', 'left') if dual else ('right',)
        self.cameras = [key for key in CAMERA_NAMES if dual or key != 'wrist_left']
        import pyarrow as arrow
        from dora_openarm_dataset_recorder.main import DatasetWriter, Episode

        self.arrow = arrow
        self.writer_type = DatasetWriter
        self.episode_type = Episode
        self.batch = uuid4().hex
        self.directory = root / self.batch
        self.next_episode = 0
        self.metadata = {
            'operation_type': 'teleop',
            'tasks': tasks,
            'equipment': {'id': 'OpenArm', 'version': '1.0',
                          'embodiments': {'arms': {'id': 'OpenArm', 'version': '1.0'}},
                          'perceptions': {'cameras': {name: {} for name in map(CAMERA_NAMES.get, self.cameras)}}},
            'frequencies': {'obs': {'arms': dict.fromkeys(self.sides, sample_hz)},
                            'action': {'arms': dict.fromkeys(self.sides, sample_hz)},
                            'cameras': dict.fromkeys(map(CAMERA_NAMES.get, self.cameras), sample_hz)},
        }

    def begin(self, pending, task_index):
        staged = pending / 'dataset'
        metadata_file = self.directory / 'metadata.yaml'
        if metadata_file.is_file():
            staged.mkdir()
            shutil.copyfile(metadata_file, staged / 'metadata.yaml')
        writer = self.writer_type(pending, 'dataset', self.metadata)
        episode = self.episode_type(number=self.next_episode, task_index=task_index)
        recording = OfficialEpisode(self, writer, episode)
        self.next_episode += 1
        return recording


class OfficialEpisode:
    def __init__(self, dataset, writer, episode):
        self.dataset = dataset
        self.writer = writer
        self.episode = episode
        self.camera_writer = writer.create_episode_writer(episode)
        self.number = str(episode.number)

    def image(self, name, stamp, jpeg):
        arrow = self.dataset.arrow
        image = arrow.Array.from_buffers(arrow.uint8(), len(jpeg), [None, arrow.py_buffer(jpeg)])
        self.camera_writer.write_camera_image(CAMERA_NAMES[name], image, stamp, 'jpeg')

    def vectors(self, state, action, side="right"):
        getattr(self.episode, side+'_observation_timestamps').append(state[0])
        getattr(self.episode, side+'_observations').append(state[1])
        getattr(self.episode, side+'_action_timestamps').append(action[0])
        getattr(self.episode, side+'_actions').append(action[1])

    def finish(self, success):
        self.episode.success = success
        self.camera_writer.finish()
        self.writer.finish_episode(self.episode)

    def publish(self, saved):
        staged = saved / 'dataset'
        directory = self.dataset.directory
        (directory / 'episodes').mkdir(parents=True, exist_ok=True)
        source = staged / 'episodes' / self.number
        target = directory / 'episodes' / self.number
        source.rename(target)
        try:
            (staged / 'metadata.yaml').replace(directory / 'metadata.yaml')
        except OSError:
            target.rename(source)
            raise
