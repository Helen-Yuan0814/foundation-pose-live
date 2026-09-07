"""Launcher smoke test with fake workers: never opens cameras or CUDA."""
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


class DualLauncherTest(unittest.TestCase):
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


if __name__ == '__main__':
    unittest.main()
