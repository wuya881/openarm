import unittest
from unittest.mock import Mock, patch
from ik_process import IKProcess


class IKProcessTests(unittest.TestCase):
    def worker(self):
        worker = IKProcess.__new__(IKProcess)
        worker.process = Mock()
        worker.process.is_alive.return_value = True
        worker.connection = Mock()
        worker.active = True
        return worker

    def test_step_timeout_discards_worker_and_cannot_reuse_late_result(self):
        worker = self.worker()
        connection, process = worker.connection, worker.process
        connection.poll.return_value = False
        with self.assertRaises(TimeoutError):worker.step({'joint': 0}, [.005, 0, 0])
        process.terminate.assert_called_once()
        connection.recv.assert_not_called()
        self.assertIsNone(worker.process)
        self.assertFalse(worker.active)
        with self.assertRaises(ValueError):worker.step({'joint': 0}, [.005, 0, 0])

    def test_failed_response_invalidates_worker_instead_of_returning_a_command(self):
        worker = self.worker()
        worker.connection.recv.return_value = (False, 'solver failed')
        with self.assertRaisesRegex(ValueError, 'solver failed'):worker.step({}, [.005, 0, 0])
        self.assertFalse(worker.active)

    def test_step_returns_only_the_result_from_its_completed_request(self):
        worker = self.worker()
        worker.connection.recv.return_value = (True, {'joint': .02})
        self.assertEqual(worker.step({'joint': 0}, [.005, 0, 0]), {'joint': .02})
        worker.connection.send.assert_called_once_with(('step', ({'joint': 0}, [.005, 0, 0])))

    def test_clear_invalidates_session_even_if_worker_has_died(self):
        worker = self.worker()
        worker.process.is_alive.return_value = False
        worker.clear()
        self.assertFalse(worker.active)
        self.assertIsNone(worker.connection)

    def test_spawn_failure_closes_both_pipe_ends_and_allows_clean_retry(self):
        worker = self.worker();worker.process = worker.connection = None
        worker.xml = '<robot/>';worker.arm = 'left'
        context = Mock();parent, child = Mock(), Mock()
        context.Pipe.return_value = (parent, child)
        process = context.Process.return_value
        process.start.side_effect = OSError('spawn failed');process.pid = None
        with patch('ik_process.multiprocessing.get_context', return_value=context):
            with self.assertRaisesRegex(OSError, 'spawn failed'):worker.begin({})
        parent.close.assert_called_once();child.close.assert_called_once()
        process.join.assert_not_called()
        self.assertIsNone(worker.process);self.assertIsNone(worker.connection)
        self.assertFalse(worker.active)


if __name__ == '__main__':unittest.main()
