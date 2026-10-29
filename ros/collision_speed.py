"""Cap near-collision jogging without raising MoveIt Servo's original scale."""
import math

COLLISION_SPEED_LIMIT = .5


def collision_speed(raw_scale):
    if type(raw_scale) not in (int, float) or not math.isfinite(raw_scale) or not 0 <= raw_scale <= 1:
        raise ValueError('碰撞速度比例缺失或无效')
    effective = min(raw_scale, COLLISION_SPEED_LIMIT) if raw_scale < 1 else 1.
    # Servo still applies raw_scale itself. Only reduce its joint command input,
    # never divide out a protective reduction or raise a small scale to the cap.
    return dict(raw_scale=raw_scale, effective_scale=effective,
                input_scale=effective/raw_scale if raw_scale else 0.)
