# Depth, normals and object classes

These options apply to the native C++ trainer. They are optional because the benefit varies with scene content. Keep the same staged rig, masks, split, steps and cap when comparing runs.

## Enable only the models you downloaded

All external models are disabled by default. Splatter360 ships no model weights and does not fetch them. Download the models yourself from the links below, review their terms and supply local paths. Python inference requires a dedicated environment with dependencies installed. Use absolute paths for its executable. Model paths can contain spaces.

| Enable flag | Local download | When it runs |
|---|---|---|
| --sam3 DIR --sam3-python EXE | [Meta SAM 3](https://huggingface.co/facebook/sam3), see [setup](sam3.md) | During new dataset generation, before feature extraction |
| --depth-anything DIR --model-python EXE | [Metric Outdoor Large files](https://huggingface.co/depth-anything/Depth-Anything-V2-Metric-Outdoor-Large-hf/tree/main) | After mapping, before native training |
| --yolo FILE --model-python EXE | [YOLO26x-seg.pt](https://github.com/ultralytics/assets/releases/download/v8.4.0/yolo26x-seg.pt) | Class labels for depth-supported points. Requires depth inference or cached depths |

Use trusted checkpoints only. The tested YOLO weight SHA-256 is 92b3de0065766a17180d6219858717dc9d03cdce8a3ca9576c97fd75aabb64f3. The tested Depth Anything model revision is 4eab4cf1983c2801c515804005214de56a4b67cc. The SAM 3 environment can be separate. The optional workers run with isolated Python (-I). No Python installation is needed for native training with --geometry alone.

~~~powershell
.\bin\splatter360.exe -i rig --from-rig --device cuda --iterations 5000 --max-gaussians 172000 --depth-anything C:\models\outdoor-large --yolo C:\models\yolo26x-seg.pt --model-python C:\venvs\vision\Scripts\python.exe -o scene.ply
~~~

To avoid rerunning inference, pass --depth-dir scene.ply.work/depth and --classes-dir scene.ply.work/labels instead of the model and Python flags. Never mix different inputs or splits in the same cache. Model flags generate fresh predictions even if a Python worker ran previously. An explicit cached directory reads data files only.

## Offline workflow

Use a staged rig with sparse/0/images.txt, cameras.txt, points3D.txt, images and masks. For a short rig already staged as "rig", the sparse-only run needs no external model.

```text
splatter360 -i rig --from-rig --geometry --device cuda --iterations 5000 --max-gaussians 172000 --background-splats 8192 -o sparse.ply
```

For metric depth, supply a local [Depth Anything V2 Metric Outdoor Large](https://huggingface.co/depth-anything/Depth-Anything-V2-Metric-Outdoor-Large-hf) snapshot containing config.json, preprocessor_config.json and model.safetensors. The [official outdoor variant](https://github.com/DepthAnything/Depth-Anything-V2/tree/main/metric_depth) uses Virtual KITTI 2 and has an 80 m range. For optional pixel labels use trusted [YOLO26x-seg](https://docs.ultralytics.com/models/yolo26/) weights. Review model and dependency licenses before redistributing. Weights and Python environments are separate from these packages.

Use a Python 3.12 environment with PyTorch and torchvision built for the same CUDA version. The test used torch 2.7.1+cu128, torchvision 0.22.1+cu128, transformers 4.53.3, Pillow, NumPy, safetensors, opencv-python and ultralytics 8.4.265. Run the Python helpers from src in the source tree or bin in the Windows package. Use a different output directory for each rig.

```text
python depth_outdoor.py rig depth --model models/outdoor-large --device cuda
python segment_yolo.py rig labels --model models/yolo26x-seg.pt --device 0
splatter360 -i rig --from-rig --depth-dir depth --classes-dir labels --device cuda --iterations 5000 --max-gaussians 172000 --background-splats 8192 -o scene.ply
```

Omit the segmentation command and --classes-dir for depth and normals only. The optional --images switch on the helpers takes the original unprefixed camN/frame-*.png tree with the same intrinsics. Both helpers skip evaluation images. The generator writes 384-square little-endian float32 optical depths in meters or uint8 class maps, mirroring the training filenames. The rig must have the same image names and calibration as the maps. Keep the input and sidecars unchanged when resuming a checkpoint.

## How it works

* --geometry uses up to 144 training faces. Sparse points must project to similar unmasked colors from at least two different ray directions. A 96-square grid keeps the nearest supported inverse depth per cell.
* --depth-dir enables geometry and fills unobserved cells using an independently estimated median scale per face. A face needs at least eight anchors and half its ratios within 30% of the median. The model supplies approximate bounds in COLMAP coordinates. The exported scene retains its original units.
* During density control the host performs a bounded depth correction with multiview support every 600 steps starting at 200. With at least three foreground conflicts and no agreeing observation, the trainer can shrink projected outliers or prune weak and oversized splats starting at step 800. The background is exempt. Image optimization remains on the selected CPU or CUDA backend.
* Metric depth provides oriented unit normals in PLY world coordinates. They come from crossing back-projected depth tangents and combining compatible directions. A zero vector means no reliable estimate. A single usable depth view may supply a normal. No lighting or material separation is performed.
* --classes-dir requires --depth-dir. The optional trailing property float class_id carries an integer from 0 through 255. Zero denotes unknown. Other values are YOLO indices plus one. The companion scene.ply.classes.json maps IDs to names. Assignments require a majority among depth-compatible observations and at least two votes from separate camera centers. Masks affect labels only. Standard COCO weights lack road, sky and tree classes. Some third-party readers assume exactly 62 floats per row and should use the depth-only output.
* PlyView displays RGB and spherical harmonics. It preserves the input file and does not yet shade normals or show semantic colors. A large scene's camera matrices update immediately while a worker sorts splats for blending. The order can lag during a turn and settles after movement stops.

## Two short MAX2 experiments

The residential and wooded sections used 59 and 79 rig positions, six faces each, 5,130 and 6,840 steps, and a 172,000-splat cap including 8,192 background splats. A local high-resolution input adapter used 736, 1,472 and 2,944 square training targets. Priors used the corresponding 768-square faces. The adapter is separate from the standard PNG loader.

| Masked PSNR across held-out faces | Baseline | Sparse geometry | Outdoor metric |
|---|---:|---:|---:|
| Street, 12 faces | 23.546 | 23.875 | 23.621 |
| Trail, 18 faces | 18.754 | 18.744 | 18.764 |

A heuristic flagged foreground splats with opacity above 0.20, maximum standard deviation above 0.01 times the optical depth, and centers closer than 65% of the scaled network depth in two withheld timestamps. Counts were 30, 29 and 37 for the street and 189, 184 and 167 for the trail. This uses the same network on withheld views, so it is a diagnostic rather than independent ground truth. No general quality improvement is established.
