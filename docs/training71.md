# Splatter360 0.7.1

## Training choices

Start with the native trainer and --geometry. Add --ssim for overlapping Gaussian windows without changing exposure, densification or opacity resets. The CUDA implementation uses two shared-memory passes per channel. A CPU reference checks the gradients. Evaluation now reports masked Gaussian SSIM for every run. Use --exposure to enable the per-view fit independently. --enhanced still includes both and now requires distinct capture times for view diversity. Start with new checkpoints.

For a six-face MAX2 dataset try --view-size 2944 --sfm-size 1472 --host-cache-mib 24576 on a machine with sufficient RAM. This increases the allowed decoded RGBA allocation to 24 GiB, with additional memory required for decoding and optimization. The default limit remains 1.2 billion pixels. GPU residency is independent and controlled by --cache-mib. A larger projection cannot recover missing optical detail.

The [paper](https://repo-sam.inria.fr/fungraph/3d-gaussian-splatting/3d_gaussian_splatting_high.pdf) motivates --paper-schedule. It initializes scales using the RMS distance to three neighbors with squared distances capped at 0.01 in normalized space, increases SH degree every 1,000 steps, and uses quarter and half linear resolution for the first and second 250 CUDA steps. Compatible faces must be divisible by four and at least 128 pixels wide. Final training step and evaluation use full size. CPU stays at full resolution. Existing normalization, optimizer and capacity limits still apply.

## Motion and privacy

--motion uses gyro energy to reduce the influence of fast rotations, with a bounded adjustment from qualified GPS speed. Missing gyro samples leave weights unchanged. On a staged rig use --sensor-video first.360 --sensor-video second.360 in chronological order, matching the frame time origin. Providing these enables motion weighting. Only --gps and --imu export the corresponding raw tracks from video. See [telemetry](telemetry.md).

--gyro-align additionally integrates MAX2 ZXY rates between consecutive front-face training timestamps up to 1.1 seconds apart. It rejects gaps over 10 ms. A shared rotation of at most 0.172 degrees needs over 1% improvement on each of two subsets of projected sparse landmark colors, with at least 32 observations per subset. This experimental rotational prior keeps the rig center fixed. It has no position, bias or rolling shutter estimator. Inspect gyro_aligned_captures in the training report. Both trial clips retained their original poses. Numerical differences from the motion-only run do not establish a gyro benefit.

## MAX2 results

Same two sections as the [0.7.0 comparison](training70.md), 172,000 splats, local cached RGB adapter and staged outdoor depth. The paper run replaces the adapter's epoch-based warmup with the step schedule above. Each entry gives masked PSNR in dB, masked SSIM and possible floater count. Candidate counts depend on estimated depth and can flag real objects. These are individual runs with CUDA variation.

| Setting | Street | Trail |
|---|---|---|
| Depth control | 23.83 / .81305 / 36 | 18.68 / .56315 / 265 |
| Motion | 23.48 / .81191 / 41 | 18.71 / .56339 / 288 |
| Motion + exposure | 23.26 / .81142 / 33 | 18.32 / .56245 / 303 |
| Motion + exposure + SSIM | 23.18 / .81295 / 44 | 18.35 / .56306 / 384 |
| SSIM | 23.40 / .81424 / 24 | 18.65 / .56358 / 340 |
| Gyro + motion | 23.45 / .81200 / 27 | 18.73 / .56319 / 306 |
| Paper schedule | 23.34 / .80867 / 35 | 18.47 / .56026 / 615 |

SSIM alone had the highest structural scores. The control gave fewer possible trail floaters. The paper schedule increased training time from 27.7 to 59.5 seconds on Street and 39.4 to 50.3 seconds on Trail. The modified warmup changes the full-resolution workload, so timing cannot isolate the effect of the other two changes.

## PLY utilities

Native output includes scene.ply.views when timed front-camera poses exist. Each line has video seconds, XYZ center, forward XYZ and up XYZ in the reconstruction frame. These relative poses contain no geographic coordinates. Both tools expect binary little-endian Splatter360 SH3 rows, optionally including class_id.

    PlyReduce scene.ply smaller.ply 0.8
    PlyTiles smaller.ply scene.ply.geo.json new-folder 18

PlyReduce reads the adjacent .views track. It ranks splats by opacity times a conservative apparent area estimate using the two largest scales and closest recorded camera. This assumes full-sphere coverage and ignores occlusion and color. An optional final minimum alpha in [0,1) excludes faint splats before ranking. Keep fraction is in (0,1]. The output preserves row bytes, order, views and available class names. Keep the source. Test displaced views before choosing a budget. Retaining 80% gave mean PSNR relative to the original PlyView renders of 38.16 dB on Street (4 views), 42.31 dB on Trail (6 views) and 41.91 dB on the full ride (8 views). These measure rendering change, not agreement with the physical scene.

PlyTiles takes an explicit georeference from georeference.py. The output folder must be new. Zoom defaults to 18 and accepts 0 through 24. Each splat center belongs to one Web Mercator XYZ tile. Load tiles.json first, then the referenced z/x/y.ply files. Coordinates remain local. Apply the manifest's shared ENU transform once. Use local min and max extents to retain neighboring tiles with overlapping splats. The manifest includes geographic and capture information. Share only with permission. An AeroAtlas streaming renderer is still needed.
