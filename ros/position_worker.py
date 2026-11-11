"""Official IK stdin/stdout worker. Never imports ROS or opens hardware."""
import contextlib
import hashlib
from importlib.metadata import version
import json
import sys
from position_process import finite_json, MAX_LINE


def main():
    solver, model_hash = None, None
    for raw in sys.stdin:
        request = {}
        try:
            if len(raw.encode('utf8')) > MAX_LINE:raise ValueError('IK request too large')
            request = finite_json(raw)
            if not isinstance(request, dict) or type(request.get('id')) is not int:
                raise ValueError('Invalid IK request')
            with contextlib.redirect_stdout(sys.stderr):
                if request.get('op') == 'init' and solver is None:
                    xml = request['xml']
                    model_hash = hashlib.sha256(xml.encode('utf8')).hexdigest()
                    if model_hash != request.get('model_hash'):raise ValueError('IK model hash mismatch')
                    installed = version('openarm_control')
                    if installed not in ('0.4.0','0.5.0'):raise ValueError('Unverified official IK version: '+installed)
                    from official_position import NominalIK
                    solver = NominalIK(xml, request['reference'], request['measured'])
                    result = dict(protocol=1, version=installed)
                elif request.get('op') == 'step' and solver is not None and request.get('model_hash') == model_hash:
                    result = solver.step(request['reference'], request['measured'], request['targets'], request['dt'])
                else:raise ValueError('Invalid IK worker operation or model')
            response = dict(id=request['id'], model_hash=model_hash, ok=True, result=result)
        except Exception as error:
            response = dict(id=request.get('id'), model_hash=model_hash, ok=False,
                            error=type(error).__name__+': '+str(error))
            print(json.dumps(response, allow_nan=False), flush=True)
            return 1
        print(json.dumps(response, allow_nan=False), flush=True)
    return 0


if __name__ == '__main__':raise SystemExit(main())
