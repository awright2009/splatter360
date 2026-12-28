# Five minutes of MAX2 footage

## Mapping

The first 300 seconds of the daylight street capture were sampled at 2 Hz, yielding 600 six-face timestamps and 3,600 perspective views at 512 × 512. This uses 944 million pixels of the 1.2 billion pixel host staging limit. At 768 × 768 the full set would exceed that limit. The scale and time span differ from the [one-minute benchmark](minute.md).

The default incremental mapper returned 31 models. The longest covered 239 consecutive timestamps from 113 to 232 seconds. The pipeline correctly rejected disconnected geometry. Reducing the minimum match and pose support thresholds did not recover the full interval.

COLMAP 4.2.1 global mapping on the same database with 12 threads registered all 600 timestamps as one model. It produced 47,172 sparse points with a mean point reprojection error of 0.460 pixels. The global pipeline logged 88.7 s for reconstruction before extracting colors. This was a separate database replay. The [README](../README.md) command runs equivalent mapping settings in the CLI. An eight-second CPU smoke test using that option registered 16 of 16 timestamps with 0.425 px error.

**Inspect the path before using it.** The median displacement was 0.0323 scene units and the largest was 0.370. Six jumps over four times the median occurred between 76 and 89 seconds. Eight direction changes exceeded 90 degrees. Low mean pixel error alone cannot validate the motion or metric scale.

## Training

Same hardware and independent RGB8 scoring method as the one-minute test. Both engines received identical geometry and masks. Each eighth timestamp starting at index four was withheld from optimization. All six views belong to the same split. Each trainer used 3,150 training views and produced 450 held-out renders at full resolution. Image targets were matched exactly before scoring. A staging attempt that exhausted Windows hard links for shared masks was excluded. The full run used copied masks. The benchmark helper now checks all faces, pose records and file lists before starting.

| Engine | Updates | Staged wall time | PSNR | SSIM |
|---|---:|---:|---:|---:|
| Spirula Vulkan | 9,000 | 227.56 s | 20.512 | 0.50130 |
| Native CUDA | 9,000 | 41.82 s | 16.831 | 0.47742 |
| Native CUDA | 36,000 | 126.94 s | 18.337 | 0.49608 |

The longer run trained from the same initial rig with a fresh 36,000-step learning rate schedule. Its time comes from the CLI total. The first two timings use an external process timer. All runs ended with 200,000 Gaussians. At 9,000 updates Spirula achieved higher PSNR in 446 views and higher SSIM in 447. The native cache uploaded each training view once using 3,303,014,400 bytes. [Measurements](../benchmarks/five-minute-reference.json) include a single trial. Other activity overlapped the reference run, including training on the incomplete staging set and a CPU build. These are indicative timings only. Staged wall time excludes decoding, camera reconstruction and independent scoring.

## CUDA change

On the original one-minute rig, the combined objective and backward GPU time fell from a baseline median of 17.30 s to 8.44 s in a development run. The new result measured 19.335 dB and 0.60937 SSIM, compared with 19.398 dB and 0.60905 for the previous median. Per-Gaussian Adam correction (18.508 dB) and halving the position learning rate (19.309 dB) did not improve the tested scene and were discarded. The checkpoint layout remains unchanged.
