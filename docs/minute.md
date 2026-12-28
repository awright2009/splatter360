# Milestone 6 • One minute of moving MAX2 footage

## Method

Windows x64, RTX 4090, CUDA 12.8, NVIDIA driver 621.01. The first minute of one daylight street recording was sampled at 2 Hz. The native pipeline decoded 1,800 frames per track and selected 120 synchronized pairs. Six 768 × 768 views per timestamp produced 720 perspective images. The reconstruction supplied identical intrinsics, poses, sparse seeds and masks to both trainers. Every eighth registered timestamp starting at index four was excluded from training, leaving 630 optimizer views and 90 evaluation views. Reconstruction uses all frames. These development images guided tuning and provide a within-scene comparison. Generalization to unseen recordings remains untested.

The primary comparison uses three runs per trainer, 9,000 updates, 200,000 final splats, fixed seed 42 and full-resolution targets. Reference is Spirula Studio Vulkan 2026.12.15 (3b01378). Its viewer is disabled, with filename splitting, ignore masks, CPU image storage, fixed scene transform, no bilateral grid or PPISP and no LPIPS. The native implementation uses a 2,048 MiB image budget, checkpoints every 500 steps, and exports conventional binary SH3 PLY. The independent RGB8 evaluator matches target pixels before comparing the respective renders. It averages masked PSNR and SSIM over valid 11×11 interiors as [described here](native.md). Each engine uses its own renderer. There is no third-party rendering of the exported PLY in this comparison.

Wall times cover loading staged data through evaluation, snapshots and output. Separate setup tools, video decoding, camera solving and independent scoring are excluded. A short interval after process exit can be included by the 40 ms memory sampler. The first pair used an equivalent development runner, the last two used tests/pair.py. Background workstation load and cache state were uncontrolled. NVML measures device-wide usage. WDDM and shared allocations make its deltas unsuitable for attributing exact memory to either trainer.

## Reproduction

From the source directory after using the [README](../README.md) command to create the rig, supply the separately extracted Spirula executable. The helper uses Python on Windows with NVML for development measurements. Scoring requires OpenCV and NumPy. The native CLI is standalone.

~~~powershell
python tests/pair.py minute.ply.work C:\path\spirula.exe build\windows-cuda\Release\splatter360.exe test1 --steps 9000
python tests/compare.py minute.ply.work minute.ply.work/results/ref-test1 minute.ply.work/cuda-test1.ply.work
~~~

Use a fresh label for each pair. Keep output folders on a drive with space for checkpoints. Rerunning SfM can give slightly different results. The original media and reconstructions stay local.

## Tuning findings

* **Sampling.** At 1 Hz, the camera solution split near 49 s into three components. Rejecting the split prevented a misleading partial benchmark. The same minute at 2 Hz registered all 120 frames in one component with 35,179 points and 0.491 px mean point error.
* **Solver.** A standalone replay of that database reduced mapper wall time from 104.0 to 65.8 s with 35,177 points, 120 registered frames and 0.491 px error. At 100 or more sampled timestamps the Ceres mapper now runs global refinement at 1.25 growth ratios and uses 1e-5 function tolerances for local and global adjustments. The original rig is retained for both trainers.
* **Scale and clearance.** A route radius of 4.10 reconstruction units overwhelmed typical local depths. When the median seed radius exceeds four times the lower quartile of first-observer distances, normalize to that quartile instead. At initialization and refinement, suppress centers within 0.1 normalized units of a sampled camera and limit each axis to 12% of the nearest sampled camera distance. This heuristic can suppress genuine close subjects. It does not enforce clearance between samples. The 3,000-step 100k-cap native development runs improved from 14.14 dB to 16.91 dB with local scale, then 17.70 dB with clearance. Lowering starting opacity to .045 produced 17.57 dB and was discarded. Spirula measured 19.00 dB at this budget. At 9,000 steps, before clearance the native result scored 16.77 dB. Excessively large foreground splats could block whole views.
* **Cache.** The 630 training images occupy 1,417.5 MiB including masks. A 1,024 MiB experiment needed 2,082 uploads over 3,000 steps. With 2,048 MiB all 630 were uploaded once. Host-side PNG decoding and hashing are parallel, with ordered signatures. CPU image scoring and writing use bounded batches. Host staging remains limited to 1.2 billion pixels and longer video can require smaller intervals. CUDA cache eviction never lowers resolution.

## Results

| Trainer | Median wall time (range), s | Internal training, s | PSNR, dB | SSIM | Peak RSS, MiB |
|---|---:|---:|---:|---:|---:|
| Native CUDA | 46.106 (45.130–47.922) | 39.123 | 19.398 | 0.60905 | 1991 |
| Spirula Vulkan | 84.143 (83.562–84.925) | 67.46 | 20.250 | 0.61967 | 2027 |

[Paired measurements](../benchmarks/minute-reference.json) show a 45.2% reduction in median elapsed time (1.82× throughput) at equal update counts. Fixed overhead matters less than in the eight-second test. Spirula leads by 0.852 dB and 0.0106 SSIM. Time to equivalent quality remains unknown. Fine branches and near foreground remain soft in native views. Both final PLYs occupy about 49.6 MB. Allow roughly 2.48 GB per native run including checkpoints versus 204 MB for the reference output.

On an eight-second eviction test, reducing the image budget from 2,048 to 3 MiB raised uploads from 84 to 175 for 175 steps. Training rose from 188 to 247 ms with a PSNR difference of 0.000002 dB.

## Profiling and outstanding work

Prioritize repeated global mapping work, native training (about 16–18 s in loss and backward processing) and CUDA SIFT extraction (about 25 s). A separate short Nsight Systems trace attributed 69.4% of GPU kernel time to 150 backward raster launches. Investigate tile overlap and gradient accumulation before changing precision. Nsight Compute hardware counters were unavailable under the driver permissions. The short trace is separate from the minute timings.

Remaining coverage includes controlled cold-cache runs, five-minute processing, other resolutions and projections, Linux and a compatible [Aertak adapter](aertak-review.md).

## Per-view checks

Spirula won 78, 81 and 80 of the 90 individual PSNR comparisons. Mean PSNR favored Spirula in every camera direction in all three trials. For cam4 at 58.025 s the gaps were 7.61, 7.50 and 4.16 dB. In trial one the native render introduced a dark patch in the clear sky near the sun. Sky treatment and foreground artifacts both warrant further work.

## Clean Windows extraction

Both executables produced previews. One full native CUDA run starting from the raw MAX2 recording took 190.77 seconds with the README minute settings. The fresh camera solve registered 120 timestamps and yielded 35,174 sparse points. The exported scene contained 200,000 Gaussians. This single run includes camera reconstruction, so compare trainers using the paired table above.
