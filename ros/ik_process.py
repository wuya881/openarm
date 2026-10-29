"""Isolate numerical IK from rclpy callback scheduling; never publish from here."""
import multiprocessing
from importlib.util import find_spec
from official_ik import OfficialIK, model_signature


def run_worker(connection, xml, arm):
    try:
        solver = OfficialIK(xml, arm)
        while True:
            action, arguments = connection.recv()
            try:
                if action == 'begin':result = solver.begin(arguments)
                elif action == 'step':result = solver.step(*arguments)
                elif action == 'clear':result = solver.clear()
                else:raise ValueError('Unknown IK request')
                connection.send((True, result))
            except Exception as error:
                connection.send((False, str(error)))
    except (EOFError, BrokenPipeError):pass
    except Exception as error:
        try:connection.send((False, str(error)))
        except (EOFError, BrokenPipeError):pass
    finally:connection.close()


class IKProcess:
    def __init__(self, xml, arm):
        if find_spec('openarm_control') is None:raise ValueError('Official IK dependency is missing')
        self.xml, self.arm, self.signature = xml, arm, model_signature(xml)
        self.process = self.connection = None
        self.active = False

    def request(self, action, arguments, timeout):
        try:
            if self.process is None or not self.process.is_alive():raise ValueError('IK process is not running')
            self.connection.send((action, arguments))
            if not self.connection.poll(timeout):raise TimeoutError('独立逆解计算超时，停止点动')
            success, result = self.connection.recv()
            if not success:raise ValueError(result)
            return result
        except Exception:
            self.close()
            raise

    def begin(self, values):
        self.active = False
        if self.process is None or not self.process.is_alive():
            self.close()
            context = multiprocessing.get_context('spawn')
            self.connection, child = context.Pipe()
            try:
                self.process = context.Process(target=run_worker, args=(child, self.xml, self.arm), daemon=True)
                self.process.start()
            except Exception:
                self.close()
                raise
            finally:child.close()
        self.request('begin', values, 8)
        self.active = True

    def step(self, values, linear):
        if not self.active:raise ValueError('IK process session is not active')
        return self.request('step', (values, linear), .06)

    def clear(self):
        self.active = False
        if self.process is None:return
        try:self.request('clear', None, .06)
        except Exception:pass

    def close(self):
        self.active = False
        process, connection = self.process, self.connection
        self.process = self.connection = None
        if connection is not None:connection.close()
        if process is not None and process.pid is not None:
            if process.is_alive():process.terminate()
            process.join(.1)
            if process.is_alive():process.kill();process.join(.1)
