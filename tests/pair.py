"""Windows/NVML development benchmark. Use an existing, trusted staged rig.
Example: python tests/pair.py out/scene.ply.work C:/path/spirula.exe build/windows-cuda/Release/splatter360.exe test1
"""
import argparse
import ctypes as c
import hashlib
import json
from pathlib import Path
import re
import subprocess
import time

FLAGS = 'train 3dgs --data input --data-format colmap --disable-viewer 1 --keep-viewer-alive 0 --output-dir-prefix results --output-dir-name run --mask-mode ignore --eval-lpips 0 --save-eval-images 1 --eval-mode filename --random-init never --steps-per-save -1 --log-performance 1 --use-ppisp 0 --use-bilateral-grid 0 --orientation-method none --scene-center none --auto-scale-poses 0 --cache-images cpu --train-resolution-divisor 1 --sampling-seed 42'
parser = argparse.ArgumentParser()
parser.add_argument('rig', type=Path)
parser.add_argument('spirula', type=Path)
parser.add_argument('native', type=Path)
parser.add_argument('label')
parser.add_argument('--steps', type=int, default=3000)
parser.add_argument('--cap', type=int, default=200000)
parser.add_argument('--cache', type=int, default=2048)
args = parser.parse_args()
root = args.rig.resolve()
if not re.fullmatch('[a-zA-Z0-9_-]+', args.label):
    parser.error('Use an alphanumeric label')
pin = json.loads((Path(__file__).resolve().parents[1]/'dependencies.lock.json').read_text())
if hashlib.sha256(args.spirula.read_bytes()).hexdigest() != pin['spirula']['executable_sha256']:
    parser.error('Unverified reference binary')
nv = c.WinDLL('nvml.dll')
dev = c.c_void_p()
if nv.nvmlInit_v2() or nv.nvmlDeviceGetHandleByIndex_v2(0, c.byref(dev)):
    raise RuntimeError('NVML GPU 0 unavailable')


def memory():
    data = (c.c_uint64*3)()
    if nv.nvmlDeviceGetMemoryInfo(dev, c.byref(data)):
        raise RuntimeError('NVML sample failed')
    return data[2]


def measure(label, cmd):
    base = peak = memory()
    rss = 0
    with (root/(label+'.log')).open('xb') as log:
        start = time.perf_counter()
        with subprocess.Popen(cmd, cwd=root, stdout=log, stderr=log) as p:
            while p.poll() is None:
                peak = max(peak, memory())
                sample = (c.c_size_t*10)()
                if c.windll.psapi.GetProcessMemoryInfo(c.c_void_p(int(p._handle)),
                                                       c.byref(sample), c.sizeof(sample)):
                    rss = max(rss, sample[1])
                time.sleep(.04)
            if p.returncode:
                raise RuntimeError(f'{label} failed, see its log')
        elapsed = time.perf_counter()-start
    result = dict(seconds=elapsed, base_vram=base, peak_device_vram=peak, peak_rss=rss)
    print(label, result, flush=True)
    (root/(label+'.measurement')).write_text(json.dumps(result))


ref = 'ref-'+args.label
run = 'cuda-'+args.label
if (root/'results'/ref).exists() or (root/(run+'.ply.work')).exists():
    parser.error('Use a fresh label')
measure(ref, [args.spirula.resolve(), *FLAGS.replace('name run','name '+ref).split(),
              '--device','0','--num-iterations',str(args.steps),'--cap-max',str(args.cap)])
info = json.loads((root/'results'/ref/'run.json').read_text())
if info['status'] != 'completed' or info['final_step'] != args.steps:
    raise RuntimeError('Incomplete reference')
measure(run, [args.native.resolve(), '-i','input','--from-rig','--device','cuda',
              '-o',run+'.ply','--iterations',str(args.steps),'--cache-mib',str(args.cache),
              '--max-gaussians',str(info['num_splats'])])
actual = json.loads((root/(run+'.ply.work')/'report.json').read_text())['training']
if actual['gaussians'] != info['num_splats']:
    print("Final counts differ", actual['gaussians'], info['num_splats'])