"""Generate per-pixel COCO IDs from local Ultralytics segmentation weights."""
import argparse
import json
import os
from pathlib import Path

os.environ["YOLO_OFFLINE"] = "true"
os.environ["YOLO_AUTOINSTALL"] = "false"
import cv2
import numpy as np
from ultralytics import YOLO


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("rig", type=Path)
    p.add_argument("output", type=Path)
    p.add_argument("--model", type=Path, required=True)
    p.add_argument("--images", type=Path)
    p.add_argument("--device", default="0")
    p.add_argument("--size", type=int, default=768)
    args = p.parse_args()
    if not args.model.is_file() or args.model.suffix.lower() != ".pt":
        p.error("Supply a trusted local YOLO segmentation checkpoint")
    model = YOLO(str(args.model))
    if model.task != "segment" or max(model.names) >= 255:
        p.error("Expected a segmentation model with at most 255 classes")
    args.output.mkdir(exist_ok=True, parents=True)
    classes = {0: "unknown", **{i + 1: label for i, label in model.names.items()}}
    (args.output / "classes.json").write_text(json.dumps(classes, indent=2), encoding="utf8")
    with (args.rig / "sparse/0/images.txt").open(encoding="utf8") as lines:
        names = []
        for line in lines:
            if not line.strip() or line.startswith("#"):
                continue
            name = Path(line.split()[-1])
            next(lines)
            if name.parent.name not in {f"cam{i}" for i in range(6)} or len(name.parts) != 2:
                p.error("Invalid rig image path")
            if name.name.startswith("train-"):
                names.append(name)
    for start in range(0, len(names), 4):
        group = names[start:start + 4]
        sources = [str(args.images / n.parent / n.name.removeprefix("train-")
                       if args.images else args.rig / "images" / n) for n in group]
        results = model.predict(sources, device=args.device, verbose=False, imgsz=args.size,
                                conf=.35, retina_masks=True)
        for name, result in zip(group, results, strict=True):
            ids = np.zeros(result.orig_shape, dtype=np.uint8)
            if result.masks is not None:
                masks = result.masks.data.cpu().numpy()
                # Write strongest instance last in overlapping pixels.
                for idx in result.boxes.conf.argsort().tolist():
                    ids[masks[idx] > .5] = int(result.boxes.cls[idx]) + 1
            dest = args.output / name.with_suffix(".u8")
            dest.parent.mkdir(exist_ok=True, parents=True)
            cv2.resize(ids, (384, 384), interpolation=cv2.INTER_NEAREST).tofile(dest)
        print(start + len(group), "/", len(names), flush=True)


if __name__ == "__main__":
    main()
