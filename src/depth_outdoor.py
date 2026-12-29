"""Generate offline metric depth priors for Splatter360 staged training faces."""
import argparse
import os
os.environ["HF_HUB_OFFLINE"] = "1"
from pathlib import Path
import numpy as np
from PIL import Image
import torch
from transformers import AutoImageProcessor, AutoModelForDepthEstimation

MODEL = "depth-anything/Depth-Anything-V2-Metric-Outdoor-Large-hf"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("rig", type=Path, help="Staged rig containing sparse/0/images.txt")
    parser.add_argument("output", type=Path)
    parser.add_argument("--model", required=True, help="Local snapshot of " + MODEL)
    parser.add_argument("--images", type=Path, help="Optional original camN/frame-*.png tree")
    parser.add_argument("--batch", type=int, default=4)
    parser.add_argument("--device", default="cuda" if torch.cuda.is_available() else "cpu")
    args = parser.parse_args()
    if args.batch <= 0:
        parser.error("batch must be positive")
    if not Path(args.model).is_dir():
        parser.error("Supply a downloaded local model directory")
    processor = AutoImageProcessor.from_pretrained(args.model, local_files_only=True, use_fast=False)
    model = AutoModelForDepthEstimation.from_pretrained(
        args.model, local_files_only=True, use_safetensors=True
    ).eval().to(args.device)
    cfg = model.config
    if (cfg.model_type != "depth_anything" or cfg.depth_estimation_type != "metric"
            or cfg.max_depth != 80 or cfg.backbone_config.hidden_size != 1024):
        parser.error("Expected " + MODEL)
    names = []
    with (args.rig / "sparse/0/images.txt").open(encoding="utf-8") as lines:
        for line in lines:
            if line.startswith("#") or not line.strip():
                continue
            name = Path(line.split()[-1])
            next(lines)
            if name.parent.name not in {f"cam{i}" for i in range(6)} or len(name.parts) != 2:
                parser.error("Invalid rig image path")
            if name.name.startswith("train-"):
                names.append(name)
    if not names:
        parser.error("No staged training images")
    with torch.inference_mode():
        for start in range(0, len(names), args.batch):
            group = names[start:start + args.batch]
            images = []
            for name in group:
                path = args.rig / "images" / name
                if args.images:
                    path = args.images / name.parent / name.name.removeprefix("train-")
                with Image.open(path) as image:
                    images.append(image.convert("RGB"))
            pixels = processor(images=images, return_tensors="pt").pixel_values.to(args.device)
            depth = model(pixel_values=pixels).predicted_depth.float()
            reduced = torch.nn.functional.interpolate(
                depth[:, None], size=(384, 384), mode="bilinear", align_corners=False
            )[:, 0].cpu().numpy()
            if not np.isfinite(reduced).all():
                raise ValueError("Nonfinite depth prediction")
            for name, data in zip(group, reduced):
                dest = args.output / name.with_suffix(".f32")
                dest.parent.mkdir(exist_ok=True, parents=True)
                tmp = dest.with_suffix(".tmp")
                data.astype("<f4").tofile(tmp)
                tmp.replace(dest)
            print(start + len(group), "/", len(names), flush=True)


if __name__ == "__main__":
    main()
