# Training Gaussian splats from a moving 360° camera

This is a source comparison with the authors’ [3D Gaussian Splatting paper](https://arxiv.org/abs/2308.04079) and [maintained implementation](https://github.com/graphdeco-inria/gaussian-splatting). The experiment below changes one part of Splatter360. It does not benchmark the upstream executable.

## Current implementation

The [0.7.1 experiments](training71.md) compare seven native configurations. The [0.7 trainer](training70.md) added inverse-depth gradients, exposure fitting, opacity resets and sparse optimizer updates. The independent SSIM option now uses the reference window size and loss weights with mask normalization. The paper preset tests three-neighbor sizing, progressive resolution and SH timing. Differences remain in camera staging, scene normalization, per-view exposure fitting, masked losses, capacity limits, depth sampling and pruning. The historical results below describe earlier builds.

## Where the trainers differed in the original baseline

| Stage | Graphdeco | Splatter360 native path |
|---|---|---|
| Initial geometry | Sparse reconstruction points, nearest-neighbor scale initialization and 0.1 opacity | Sparse rig points, initial foreground opacity about 0.18. Optional background shell with fixed positions |
| Optimization | PyTorch parameters with a differentiable CUDA rasterizer | C++ and CUDA with a CPU reference path. Masks exclude invalid pixels |
| Image loss | Default 0.8 L1 + 0.2 (1 − SSIM), overlapping Gaussian windows, 11 × 11 with σ = 1.5 in the reference Python path | 0.8 L1 + 0.1 (1 − SSIM) using masked 8 × 8 blocks. Different windowing and weighting change edge gradients |
| Directional color | Raise spherical harmonic degree every 1,000 steps to degree 3 | Raise degree at steps 500, 1,200 and 2,000 |
| Adaptive density | Default 30k steps. Clone or split after step 500 every 100 steps until 15k. Track screen radius and prune weak or oversized splats | Bounded growth, with a hard memory budget. The long-route experiment allowed growth until 82% of each section’s steps. Screen-gradient units differ, so the upstream threshold cannot simply be copied |
| Opacity | During density control, periodically cap opacity at 0.01 and clear optimizer moments. Default interval 3,000 steps | No periodic reset in the baseline |
| Depth | The maintained repo offers an optional depth regularizer added after the original paper | No depth supervision in this run |

Read the upstream [training loop](https://github.com/graphdeco-inria/gaussian-splatting/blob/main/train.py), [defaults](https://github.com/graphdeco-inria/gaussian-splatting/blob/main/arguments/__init__.py), [Gaussian model](https://github.com/graphdeco-inria/gaussian-splatting/blob/main/scene/gaussian_model.py) and [loss functions](https://github.com/graphdeco-inria/gaussian-splatting/blob/main/utils/loss_utils.py). See also the [depth update](https://github.com/graphdeco-inria/gaussian-splatting#depth-regularization).

## One change tested in isolation

A local CUDA experiment used 25 rig timestamps, six 2,944-pixel square faces per timestamp and one held-out timestamp. Both variants used 5,184 updates with a 70,000-splat limit including a 4,096-splat background. The variant capped foreground opacity at 0.01 at step 3,000 and cleared its opacity moments. The background was left alone.

| Masked PSNR in dB | Baseline | Reset |
|---|---:|---:|
| Four horizontal faces, mean | 24.996 | 24.930 |
| Up | 33.783 | 37.100 |
| Down | 21.807 | 21.874 |
| All six, mean | 25.929 | 26.449 |

The sky accounts for the apparent improvement. Every horizontal view lost a little quality. One timestamp cannot establish a general result or count floaters, so the full-route experiment retained the baseline.

## Priorities for reducing floaters

1. **Check the camera trajectory first.** Flag implausible changes in rig position, orientation and speed. Compare across seams and repeat visits. Reprojection residuals alone can hide a disconnected or misplaced stretch.
2. **Test masks on identical camera poses.** Union the geometric exclusion with per-frame rider and bicycle masks before feature extraction and training. Track coverage and missed edges. Moving vehicles and thin structures need separate checks.
3. **Measure support in other views.** Track projected radius and visibility across separate camera centers before pruning. Protect distant scenery and the sky. Evaluate crops from displaced cameras because an incorrect foreground splat can look convincing from the training path.
4. **Test depth and density schedules independently.** Try confidence-weighted depth on weakly textured pavement and walls, then compare overlapping SSIM windows and earlier density cutoff. Report horizontal holdouts, sky, runtime and peak memory separately. Match scene scale, camera calibration and test frames across variants.

The long-route staging, local GPS fits and block fusion were experimental offline processing. The standard CLI does not perform the entire multi-chapter workflow automatically.
