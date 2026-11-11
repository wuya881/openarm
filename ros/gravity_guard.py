"""Gravity heartbeat status validation shared by sessions and the VR relay."""
import math


class GravityMonitor:
    def __init__(self):
        self.sample = None

    def observe(self, data, model_hash, ros_now, now):
        values = list(data)
        if (len(values) != 20 or any(not math.isfinite(v) for v in values)
                or len(model_hash) != 64 or any(c not in '0123456789abcdef' for c in model_hash)):
            raise ValueError('重力状态格式无效')
        stamp, sequence, health, applied, target, maximum = values[:6]
        if (not 0 <= ros_now-stamp < .3 or stamp <= 0 or sequence < 0 or sequence != int(sequence)
                or health not in (0, 1, 2, 3) or not 0 <= applied <= .25
                or not 0 <= target <= .25 or maximum < 0
                or abs(maximum-max(abs(t) for t in values[6:])) > 1e-6):
            raise ValueError('重力状态过期或越界')
        if self.sample is not None and sequence <= self.sample['sequence']:
            raise ValueError('重力状态序号重复或倒退')
        self.sample = dict(hash=model_hash, received=now, source_at=now-(ros_now-stamp),
                           sequence=sequence, health=int(health), applied=applied,
                           target=target, maximum=maximum)

    def current(self, now, model_hash):
        sample = self.sample
        if sample is None or not 0 <= now-sample['source_at'] < .3:
            raise ValueError('重力补偿状态过期')
        if sample['hash'] != model_hash:
            raise ValueError('重力补偿模型与实机模型不一致')
        return sample

    def capture(self, now, model_hash, present):
        if not present and self.sample is None:
            return None
        sample = self.current(now, model_hash)
        if sample['health'] == 3:
            raise ValueError('重力控制器已锁定故障')
        if sample['health'] == 1 or abs(sample['applied']-sample['target']) > .001:
            raise ValueError('等待重力补偿渐变稳定后再启用VR')
        if sample['target'] == 0:
            return None
        if sample['health'] != 2:
            raise ValueError('重力补偿尚未稳定')
        return (model_hash, sample['target'])

    def check(self, signature, now, model_hash):
        if signature is None:
            if self.sample is not None:
                sample = self.current(now, model_hash)
                if sample['target'] > 0 or sample['applied'] > 0 or sample['health'] == 3:
                    raise ValueError('VR期间重力状态变化，请停止后重新启用')
            return
        sample = self.current(now, signature[0])
        if (sample['health'] != 2 or abs(sample['target']-signature[1]) > 1e-8
                or abs(sample['applied']-signature[1]) > .001):
            raise ValueError('重力补偿故障、比例改变或正在渐变')
