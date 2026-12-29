# Distant background for native training

Use this option when a reconstructed foreground leaves gaps in sky or distant scenery. It reserves part of the Gaussian budget for a sphere around the cameras and seed points. CPU and CUDA train its color while keeping positions, scales and opacity fixed. Only the remaining foreground can split or be pruned. The default remains off. Supply 256 through 65,536 anchors and leave enough capacity for the foreground. Keep the same count when resuming.

From an existing unmasked rig, run

~~~powershell
splatter360.exe -i rig --from-rig --device cuda --cache-mib 4096 -o sky.ply --iterations 9000 --max-gaussians 200000 --background-splats 16384
~~~

The PLY includes the distant layer. Start a viewer inside it at a recorded camera pose. A bounding-box view can show only the outside. The sphere represents distant color and has no measured depth. Leave it off for exports intended for surface measurement.

## Five-minute recording

The [existing rig](five-minute.md) has 3,150 training views and 450 withheld views at 512 × 512. Each run used a 200,000 Gaussian limit. Scores average per-image metrics on the same withheld images. See the [aggregate results](../benchmarks/background-reference.json).

| Trainer | Updates | Background count | PSNR (dB) | SSIM | Seconds |
|---|---:|---:|---:|---:|---:|
| Spirula Vulkan | 9,000 | default | 20.561 | 0.50153 | 212.98 |
| CUDA baseline | 9,000 | 0 | 16.793 | 0.47583 | 41.23 |
| CUDA | 9,000 | 4,096 | 19.097 | 0.49741 | 45.03 |
| CUDA | 9,000 | 16,384 | 19.427 | 0.49763 | 44.51 |
| CUDA baseline | 36,000 | 0 | 18.337 | 0.49608 | 126.94 |
| CUDA | 36,000 | 16,384 | 19.878 | 0.50945 | 136.84 |

At 9,000 updates, 16,384 anchors improved PSNR over the baseline on 429 of 450 views. At 36,000 updates native CUDA had higher mean SSIM than Spirula at 9,000 and trailed by 0.683 dB. The baseline and Spirula runs come from earlier experiments including the [sequential comparison](motion.md). Background runs use CLI total time from staged input on the RTX 4090. Timings exclude upstream reconstruction. These single runs on one recording cannot establish speed at equal visual quality or predict other scenes.

A fresh 9,000-update run with the packaged CUDA executable and 16,384 anchors took 44.94 seconds and reported 19.357 dB. The two PLY outputs differed. The table records the original full external scoring pass.
