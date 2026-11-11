"""Bounded read-only MoveIt state checks for one immutable trajectory candidate."""
import threading
import time


def check_validity_batch(client, requests, executor=None):
    started = time.monotonic()
    deadline = started + .1
    for offset in range(0, len(requests), 6):
        pending = []
        try:
            for request in requests[offset:offset + 6]:
                now = time.monotonic()
                if now >= deadline:
                    raise TimeoutError('整批碰撞查询超过 100 ms')
                finished = threading.Event() if executor is None else None
                future = client.call_async(request)
                pending.append((future, finished, min(deadline, now + .06)))
                if finished is not None:
                    future.add_done_callback(lambda _, event=finished: event.set())
            for index, (future, finished, until) in enumerate(pending, offset + 1):
                if not future.done():
                    remaining = max(0., until - time.monotonic())
                    if executor is None:
                        finished.wait(remaining)
                    else:
                        executor.spin_until_future_complete(future, timeout_sec=remaining)
                if not future.done() or time.monotonic() > until:
                    elapsed_ms = 1000 * (time.monotonic() - started)
                    raise TimeoutError(f'组合姿态碰撞查询超时，第 {index}/{len(requests)} 个，整批已用 {elapsed_ms:.0f} ms')
                response = future.result()
                if response is None or not response.valid:
                    raise ValueError('双臂组合姿态碰撞检查未通过')
        finally:
            for future, _, _ in pending:
                if not future.done():
                    future.cancel()
