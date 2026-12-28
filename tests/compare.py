"""Re-score the saved RGB8 renders against a single staged MAX2 rig.
Usage: python tests/compare.py RIG_WORK SPIRULA_RUN NATIVE_WORK [...]
Requires NumPy and OpenCV for offline development benchmarks only.
"""
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
import sys
import cv2
import numpy as np


def measure(gt, render, mask):
    def blur(x):
        return cv2.GaussianBlur(x, (11, 11), 1.5)

    x, y = gt.astype(np.float32)/255, render.astype(np.float32)/255
    a, b = blur(x), blur(y)
    numerator = (2*a*b+.0001)*(2*(blur(x*y)-a*b)+.0009)
    denominator = (a*a+b*b+.0001)*(blur(x*x+y*y)-a*a-b*b+.0009)
    valid = mask > 0
    interior = cv2.erode(mask, np.ones((11, 11), np.uint8)) > 0
    interior[:5] = interior[-5:] = False
    interior[:, :5] = interior[:, -5:] = False
    assert valid.any() and interior.any()
    return [-10*np.log10(np.mean((x[valid]-y[valid])**2, dtype=float)),
            np.mean((numerator/denominator)[interior], dtype=float)]


def compare(root, ref, *runs):
    data = root/'input'
    names = [line.split()[-1] for line in
             (data/'sparse/0/images.txt').read_text().splitlines()
             if '/eval-' in line]
    targets = [cv2.imread(str(data/'images'/name)) for name in names]
    # Find the candidate in linear time, then verify exact pixel identity.
    by_pixels = {hashlib.sha256(t).digest(): i for i, t in enumerate(targets)}
    assert len(by_pixels) == len(targets), "Duplicate target images"
    lookup = {}
    for path in ref.glob('eval-gt-*.png'):
        gt = cv2.imread(str(path))
        idx = by_pixels[hashlib.sha256(gt).digest()]
        assert np.array_equal(gt, targets[idx])
        assert idx not in lookup
        lookup[idx] = path.with_name(path.name.replace('-gt-', '-render-'))
    assert len(lookup) == len(names) > 0
    def score(i):
        name = names[i]
        mask = cv2.imread(str(data/'masks'/name), 0)
        paths = [lookup[i]] + [run/f'render-{i}.png' for run in runs]
        return [measure(targets[i], cv2.imread(str(p)), mask) for p in paths]

    with ThreadPoolExecutor(max_workers=4) as workers:
        rows = list(workers.map(score, range(len(names))))
    return {p.name: dict(mean=np.mean(scores, axis=0).tolist(), views=scores.tolist())
            for p, scores in zip([ref, *runs], np.array(rows).transpose(1, 0, 2))}


if __name__ == '__main__':
    print(json.dumps(compare(*map(Path, sys.argv[1:])), indent=2))