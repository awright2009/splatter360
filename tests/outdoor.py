"""Benchmark ten seconds of the outdoor sample, reusing a scratch directory."""
import json
from pathlib import Path
import subprocess
import sys

results = {}
for device in ("cuda", "cpu"):
    results[device] = []
    for run in range(3):
        args = [f"build/windows-{device}/Release/splatter360.exe", "-i", sys.argv[1],
                "--device", device, "--duration", "10", "--fps", "2",
                "--view-size", "512", "--preview-dir", "out/outdoor/"+device,
                "--overwrite"]
        result = subprocess.run(args, capture_output=True, timeout=90)
        if result.returncode:
            raise RuntimeError(result.stderr)
        data = json.loads(result.stdout)
        p = data["preview"]
        assert p["selected"] == 20 and p["max_skew_us"] == 0
        assert p["dropped"] == [0, 0]
        results[device].append(data)
        print(device, run, p["total_ms"], flush=True)
Path("benchmarks/outdoor.json").write_text(json.dumps(results, indent=2))
