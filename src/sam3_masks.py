"""Optional offline segmentation worker embedded in the Splatter360 CLI."""
import json
import os
from pathlib import Path

os.environ["HF_HUB_OFFLINE"] = "1"
os.environ["HF_HUB_DISABLE_TELEMETRY"] = "1"


def segmenter(config):
    import torch
    from transformers import Sam3Model, Sam3Processor

    device = config["device"]
    path = config["model"]
    processor = Sam3Processor.from_pretrained(path, local_files_only=True)
    model = Sam3Model.from_pretrained(
        path, local_files_only=True, use_safetensors=True
    ).to(device).eval()

    @torch.inference_mode()
    def predict(image, prompt):
        batch = processor(images=image, text=prompt, return_tensors="pt").to(device)
        result = processor.post_process_instance_segmentation(
            model(**batch), threshold=config["threshold"], mask_threshold=0.5,
            target_sizes=batch["original_sizes"].tolist()
        )[0]
        masks = result["masks"]
        if len(masks):
            return masks.bool().any(dim=0).cpu().numpy()
        return None

    return predict


def apply(root, config, predict):
    import numpy as np
    from PIL import Image, ImageFilter

    frames = json.loads((root / "manifest.json").read_bytes())["frames"]
    stats = dict(views=0, detected_views=0, excluded_pixels=0,
                 prompts=config["prompts"], threshold=config["threshold"],
                 padding=config["padding"], device=config["device"])
    for i, frame in enumerate(frames):
        name = frame["prefix"] + ".png"
        if not name.startswith("frame-") or not name[6:-4].isdigit():
            raise ValueError("Invalid frame name")
        for face in range(6):
            cam = f"cam{face}"
            dst = root / "masks" / cam / (name + ".png")
            with Image.open(root / "images" / cam / name) as src:
                rgb = src.convert("RGB")
            with Image.open(dst) as src:
                keep = np.array(src.convert("L"))
            if rgb.size != keep.shape[::-1]:
                raise ValueError("Mask dimensions disagree")
            union = np.zeros(keep.shape, dtype=bool)
            for prompt in config["prompts"]:
                detected = predict(rgb, prompt)
                if detected is not None:
                    if detected.shape != keep.shape:
                        raise ValueError("Unexpected SAM 3 output size")
                    union |= detected
            stats["views"] += 1
            if not union.any():
                continue
            stats["detected_views"] += 1
            if config["padding"]:
                union = np.asarray(Image.fromarray(union.astype("uint8")).filter(
                    ImageFilter.MaxFilter(2 * config["padding"] + 1))) != 0
            stats["excluded_pixels"] += int(np.count_nonzero(union & (keep != 0)))
            keep[union] = 0
            if not keep.any():
                raise ValueError(f"Empty training mask at {cam}/{name}")
            # Dataset masks can be hard links to the same per-face template.
            tmp = dst.with_suffix(".partial")
            Image.fromarray(keep).save(tmp, format="PNG")
            os.replace(tmp, dst)
        if i % 10 == 0:
            print(f"Segmented {i+1}/{len(frames)} timestamps", flush=True)
    if not stats["detected_views"]:
        print("Warning: no SAM 3 instances met the threshold", flush=True)
    (root / "sam3-result.json").write_text(json.dumps(stats), encoding="utf-8")
    return stats


if __name__ == "__main__":
    cfg = json.loads(Path("sam3-config.json").read_bytes())
    apply(Path.cwd(), cfg, segmenter(cfg))
