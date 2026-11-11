import json
import sys
import time
import unittest
import threading


class PositionProcessTests(unittest.TestCase):
    def transport(self, body):
        import position_process
        self.assertTrue(hasattr(position_process, 'JsonProcess'), 'Missing bounded external IK transport')
        script = 'import sys,json,time\nfor line in sys.stdin:\n r=json.loads(line)\n '+body+'\n'
        process = position_process.JsonProcess([sys.executable,'-u','-c',script], 'model')
        self.addCleanup(process.close)
        return process

    def test_round_trip_and_increasing_request_ids(self):
        process = self.transport("print(json.dumps(dict(id=r['id'],model_hash=r['model_hash'],ok=True,result=r['value'])),flush=True)")
        self.assertEqual(process.request(dict(value=[1,2]), 1), [1,2])
        self.assertEqual(process.request(dict(value=[3]), 1), [3])

    def test_stale_or_wrong_model_response_is_terminal(self):
        for field in ("id=r['id']-1,model_hash=r['model_hash']", "id=r['id'],model_hash='wrong'"):
            process = self.transport('print(json.dumps(dict('+field+',ok=True,result={})),flush=True)')
            with self.assertRaises(ValueError):process.request({}, 1)
            with self.assertRaises(RuntimeError):process.request({}, 1)

    def test_timeout_and_eof_fail_closed(self):
        for body in ('time.sleep(3)', 'sys.exit(0)'):
            process = self.transport(body)
            with self.assertRaises((TimeoutError, RuntimeError)):process.request({}, .1)
            self.assertIsNotNone(process.proc.poll())

    def test_nonfinite_and_oversized_responses_are_rejected(self):
        for body in ("print('{\"x\": NaN}',flush=True)", "print('a'*1048577,flush=True)"):
            process = self.transport(body)
            with self.assertRaises((ValueError, RuntimeError)):process.request({}, 1)

    def test_worker_error_is_visible_and_terminal(self):
        process = self.transport("print(json.dumps(dict(id=r['id'],model_hash=r['model_hash'],ok=False,error='numerical failure')),flush=True)")
        with self.assertRaisesRegex(ValueError, 'numerical failure'):process.request({}, 1)

    def test_timeout_also_bounds_a_worker_that_never_reads_large_input(self):
        from position_process import JsonProcess
        process = JsonProcess([sys.executable,'-u','-c','import time;time.sleep(4)'], 'model')
        self.addCleanup(process.close)
        result = []
        def request():
            try:process.request(dict(xml='x'*200000), .05)
            except Exception as error:result.append(error)
        started = time.monotonic()
        thread = threading.Thread(target=request, daemon=True)
        thread.start(); thread.join(.4)
        if thread.is_alive():process.close();thread.join(1)
        self.assertLess(time.monotonic()-started, .4)
        self.assertIsInstance(result[0], TimeoutError)
        self.assertIsNotNone(process.proc.poll())
