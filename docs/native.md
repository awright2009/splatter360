# Milestone 5 • Native Gaussian training

See [the one-minute study](minute.md) for 0.6 changes to normalization, camera clearance, image caching and mapping. This page records the original milestone 5 baseline.

## Run and resume

Use the README command to reconstruct a MAX2 clip and train. The following commands reuse the staged input from a successful native or reference run, bypassing video and SfM. Use different destinations for experiments and keep the original staged inputs. The supported input is the generated six-camera perspective dataset. Arbitrary COLMAP exports lack the expected filename split and masks.

~~~powershell
$rig = 'street.ply.work\input'
.\bin\splatter360.exe -i $rig --from-rig -o trial.ply --device cuda --iterations 3000 --max-gaussians 64022 --stop-after 1500
.\bin\splatter360.exe -i $rig --from-rig -o final.ply --device cuda --iterations 3000 --max-gaussians 64022 --resume trial.ply.work\step-1500.s360
~~~

A planned stop reports paused and leaves a checkpoint. Ctrl+C requests a checkpoint after the current update and exits 130. Snapshots are written every 500 iterations and at completion by renaming a new partial file. They store FP32 model and optimizer state, refinement accumulators, iteration and a versioned signature covering input file digests, normalization, opacity, cap and schedule. A CRC checks payload integrity. Each epoch shuffles using seed 42 plus the zero-based epoch. Resume with the same build, total iteration goal, cap, initial opacity and rig. Keep enough disk space for all snapshots (716 bytes per splat per snapshot plus headers). Use trusted local inputs.

## RTX 4090 comparison

Three sequential pairs using driver 621.01, Spirula 2026.12.15 (3b01378) and Splatter360 0.5.0. Each pair used identical staged data from eight seconds at 2 Hz, 10,767 points, 84 training images, 12 held-out images and 768 × 768 pinholes. Both used 3,000 updates. Spirula ran first with a 200,000 cap. Native caps matched its actual final counts of 64,022, 64,060 and 64,227. The preset defaults to a 200,000 cap. See [per-run measurements](../benchmarks/native-reference.json).

| Median | Spirula Vulkan | Native CUDA |
|---|---:|---:|
| Process wall time | 39.61 s | 9.94 s |
| Range | 38.39–39.75 s | 9.80–10.19 s |
| Masked RGB PSNR | 21.72 dB | 21.99 dB |
| Interior RGB SSIM | 0.7390 | 0.7473 |
| Peak process working set | 769 MiB | 413 MiB |
| Approximate device memory increase | 245 MiB | 655 MiB |
| Run folder including snapshots | 35 MiB | 225 MiB |
| Final PLY | 15.2 MiB | 15.2 MiB |

Wall time covers process startup, loading, training, evaluation and export from an existing rig. Excludes video processing, reconstruction and the independent scorer. Timings sampled by an external process at ~40 ms intervals. Peak device usage comes from NVML device-wide used bytes minus a pre-run reading. Other processes, driver allocations and WDDM affect these observations. Storage counts logical file lengths inside each run folder, excluding shared inputs and the additional published native PLY.

The 3.99× ratio describes short standalone jobs. Spirula reached step 101 at 25.34 s in the first run. Steady-state throughput and longer clips may differ substantially. Cache state uncontrolled. A separate full native run from video took 49.54 s including fresh SfM, finishing with 195,910 splats. No paired video-to-video speedup is inferred.

The scorer matches each reference target by exact RGB pixels, then compares both render sets to the same input with the same mask. Mean per-image PSNR uses RGB8 and positive mask pixels. SSIM uses an 11×11 Gaussian window with sigma 1.5, C1=.0001 and C2=.0009 on [0,1] values, excluding image edges and windows touching invalid pixels. Geometric reconstruction used all poses. Metrics assess interpolation at held-out timestamps, without testing extrapolation or independent geometry. Each trainer renders its own final model before export. PLY syntax and numeric checks do not establish third-party viewer parity.

~~~powershell
python tests/compare.py street.ply.work street.ply.work/results/run final.ply.work
~~~

Use the work directory from a Spirula job as the first argument above. Optional Python dependencies are NumPy and OpenCV. At 2,000 native steps (7.86 s) PSNR reached 21.81 dB but SSIM was 0.7364. At 3,000 both metrics exceeded the reference in every pair. These are sampled endpoints, with no claim about the earliest threshold crossing. With the full cap at 3,000 steps a separate native run took 12.95 s, yielding 196,089 splats, 21.89 dB and 0.7624 SSIM. More splats improve some detail and can hurt PSNR. Fine branches blur and foreground motion leaves streaks. Seam continuity and floaters across arbitrary novel trajectories remain unquantified.

## Implementation and limits

* Means are centered on the mean camera center and divided by median seed distance. A CPU KD-tree initializes isotropic scale to 0.8 times nearest distance, clamped to [0.0005, 0.08]. Rotations start at identity, opacity defaults to 0.18 and sparse colors seed SH DC. Export reverses the similarity and writes channel-major SH.
* Projection uses the perspective Jacobian and rotated scale axes, with 0.3 pixel squared diagonal filtering. The tile limit is 16 million intersections per view. Pixel contributions outside squared radius 12 or below alpha .001 are skipped. Compositing stops below transmittance .0001.
* The objective is 0.8 L1 plus 0.2 times (1−SSIM)/2 over valid RGB channels, using masked population moments on disjoint 8×8 blocks weighted by valid count. Training and evaluation SSIM differ. FP32 Adam uses beta values .9 and .999. Position rate decays exponentially from .0012 to .00006. Log scales, rotation, opacity, DC and higher SH use .009, .003, .045, .018 and .0015. SH advances at steps 500, 1200 and 2000.
* Every 150 steps from 200 through 82% of the schedule, prune opacity logits below −5.3 or any log scale above −0.7. Grow by up to 20% ranked by mean position gradient above 2e−7. Split along the longest axis above .008 and clone with offset otherwise. Divide opacity, reset split moments and initialize new moments to zero. No periodic opacity reset.
* GPU stages in the JSON array are projection, binning/sort, forward, loss/backward, Adam in milliseconds. Backward dominated. Switching each warp from 16×2 to 8×4 pixels reduced this stage from 3.18 s to 3.08 s in adjacent runs near 64k. The difference is small and noisy. Host refinement and snapshot transfers remain significant.
* The initial implementation uses FP32 arrays of point records, full-resolution training and a resident RGB-mask cache limited to 1.2 billion pixels. It needs adequate GPU memory. Streaming, structure-of-arrays optimization, progressive resolution, spherical training and reduced precision remain future experiments. CPU supports real updates and export. No full-clip CPU speed claim.
* CTest covers central differences through two composited Gaussians and masked loss, a tiny CPU fixture, byte-identical single-thread CPU resume, incompatible settings and corrupt snapshots. GPU atomics can reorder additions. A CUDA stop at 154 and resume through 350 differed from continuous training by 0.000014 dB. Windows x64 tested. Linux unverified.

## Kernel selection

Reviewed [gsplat](https://github.com/nerfstudio-project/gsplat) and [OpenSplat](https://github.com/pierotofy/OpenSplat) alongside the existing [PERF-GS review](aertak-review.md) and [Spirula review](spirula-review.md). The project uses original host/device math and CUDA toolkit primitives to share gradients with the standalone CPU path and avoid adding framework or external trainer requirements. Neither repository's kernels were imported.