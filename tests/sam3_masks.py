"""Exercise mask composition with synthetic detections, no weights or internet."""
import importlib.util
import json
import os
from pathlib import Path
import tempfile
import numpy as np
from PIL import Image

spec = importlib.util.spec_from_file_location(
    "worker", Path(__file__).resolve().parents[1] / "src/sam3_masks.py")
worker = importlib.util.module_from_spec(spec)
spec.loader.exec_module(worker)

with tempfile.TemporaryDirectory() as folder:
    root = Path(folder)
    base = root / "template.png"
    keep = np.full((16, 16), 255, dtype=np.uint8)
    keep[:, 0] = 0
    Image.fromarray(keep).save(base)
    (root / "manifest.json").write_text(json.dumps(
        {"frames": [{"prefix": f"frame-{i}"} for i in range(2)]}))
    for face in range(6):
        for sub in ("images", "masks"):
            (root / sub / f"cam{face}").mkdir(parents=True)
        for i in range(2):
            Image.new("RGB", (16,16), (i,0,0)).save(
                root / "images" / f"cam{face}/frame-{i}.png")
            os.link(base, root / "masks" / f"cam{face}/frame-{i}.png.png")

    def predict(rgb, prompt):
        if rgb.getpixel((0, 0))[0] == 0:
            return None
        v = np.zeros((16,16), dtype=bool)
        v[6, 5 if prompt == "person" else 11] = True
        return v

    cfg = dict(device="cpu", prompts=["person", "bicycle"], threshold=.5, padding=1)
    report = worker.apply(root, cfg, predict)
    assert report["views"] == 12 and report["detected_views"] == 6
    assert report["excluded_pixels"] == 108
    assert np.array_equal(np.asarray(Image.open(base)), keep)
    for face in range(6):
        m = root / "masks" / f"cam{face}"
        assert np.array_equal(np.asarray(Image.open(m / "frame-0.png.png")), keep)
        result = np.asarray(Image.open(m / "frame-1.png.png"))
        assert not result[:,0].any() and result[6,6] == result[6,11] == 0
print("Mask union, dilation and hard-link isolation passed")
