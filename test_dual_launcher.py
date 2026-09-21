"""Launcher smoke test with fake workers: never opens cameras or CUDA."""
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


class DualLauncherTest(unittest.TestCase):
    def test_background_worker_restores_graceful_stop_signals(self):
        # Exercise the real entry point before loading any camera/CUDA state.
        # A background shell inherits ignored SIGINT; TERM must also clean up.
        root = Path(__file__).resolve().parent
        for stop_signal in ('SIGINT', 'SIGTERM'):
            script = r"""
import ast, os, signal, sys
from pathlib import Path
signal.signal(signal.SIGINT, signal.SIG_IGN)
source = ast.parse(Path(sys.argv[1]).read_text())
main = next(n for n in source.body if isinstance(n, ast.FunctionDef) and n.name == 'main')
def stop_at_arguments():
    os.kill(os.getpid(), getattr(signal, sys.argv[2]))
    raise AssertionError('Shutdown signal was ignored')
namespace = {'signal': signal, 'parse_args': stop_at_arguments}
exec(compile(ast.Module(body=[main], type_ignores=[]), 'interactive.py', 'exec'), namespace)
try:
    namespace['main']()
except KeyboardInterrupt:
    print('graceful stop')
"""
            result = subprocess.run(['python3', '-c', script,
                                     str(root / 'FoundationPose/interactive.py'), stop_signal],
                                    capture_output=True, text=True, timeout=3)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn('graceful stop', result.stdout)

    def test_restart_does_not_wait_for_previous_jsonl_size(self):
        root = Path(__file__).resolve().parent
        with tempfile.TemporaryDirectory() as temp:
            work = Path(temp)
            for name in ("run_live.sh", "run_dual_live_parallel.sh", "run_dual_live_adaptive.sh"):
                shutil.copyfile(root / name, work / name)
            output = work / "FoundationPose/output"
            output.mkdir(parents=True)
            (output / "poses_primary.jsonl").write_text("old recording" * 10000)
            fake = work / "python"
            fake.write_text('''#!/usr/bin/python3
import json, os, sys, time
from pathlib import Path
a=sys.argv[1:]
def arg(name): return a[a.index(name)+1]
serial=arg('--camera_serial')
Path(os.environ['WORKER_LOG']+serial).write_text(json.dumps(a))
Path(os.environ['WORKER_LOG']+serial+'-threads').write_text(json.dumps({k:os.environ.get(k) for k in ['OMP_NUM_THREADS','MKL_NUM_THREADS','OPENBLAS_NUM_THREADS','NUMEXPR_NUM_THREADS']}))
if '--ready_file' in a:
    Path(arg('--ready_file')).write_text('fresh_tracking_ready\\n')
    try: time.sleep(5)
    except KeyboardInterrupt: pass
else:
    time.sleep(.1)
''')
            fake.chmod(0o755)
            env = dict(os.environ, PATH=str(work) + os.pathsep + os.environ['PATH'],
                       WORKER_LOG=str(work / 'worker-'), FOUNDATIONPOSE_CPU_THREADS='1')
            result = subprocess.run(['bash', str(work / 'run_dual_live_adaptive.sh')],
                                    env=env, cwd=work, capture_output=True, text=True, timeout=8)
            self.assertEqual(result.returncode, 0, result.stderr)
            for serial in ('024122061301', '810512060304'):
                args = json.loads((work / ('worker-' + serial)).read_text())
                self.assertEqual(args[args.index('--track_refine_iter') + 1], '2')
                self.assertIn('FoundationPose/config/dual_camera_mug_meat_can.yml', args)
                threads = json.loads((work / ('worker-' + serial + '-threads')).read_text())
                self.assertTrue(all(value == '1' for value in threads.values()))
            self.assertIn('--ready_file', json.loads((work / 'worker-024122061301').read_text()))
            primary = json.loads((work / 'worker-024122061301').read_text())
            table = json.loads((work / 'worker-810512060304').read_text())
            def value(args,name): return args[args.index(name)+1]
            self.assertEqual(value(primary,'--recovery_state_file'),value(table,'--peer_recovery_state_file'))
            self.assertEqual(value(table,'--recovery_state_file'),value(primary,'--peer_recovery_state_file'))
            self.assertEqual(value(primary,'--recovery_lock_file'),value(table,'--recovery_lock_file'))


if __name__ == '__main__':
    unittest.main()
