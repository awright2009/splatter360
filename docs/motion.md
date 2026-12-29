# Directional masking and the five-minute route

## Repeat with sequential timing

On the original [five-minute rig](five-minute.md), the two 9,000-step jobs ran in sequence with no concurrent project builds, other trainers or camera solves. Both ended with 200,000 Gaussians. Scoring used the same 450 withheld views with exact target matching. See the [measurement record](../benchmarks/isolated-reference.json).

| Engine | Staged wall time | Internal trainer | PSNR | SSIM |
|---|---:|---:|---:|---:|
| Spirula Vulkan | 212.980 s | 165.167 s | 20.561 dB | 0.50153 |
| Native CUDA | 41.234 s | 26.908 s | 16.793 dB | 0.47583 |

This single pair measures a 5.17× ratio at equal update counts. Spirula won 447 of 450 PSNR comparisons. Differences in quality, renderer, evaluation and output handling prevent inferring a matched-quality speedup. The native build for the repeat was 0.6.1. The new mask affects dataset generation only.

## Rider experiment

The standard 36° nadir mask left the rider visible in two faces. With the camera mounted as in this recording, add `--exclude-cone 12 -48 26` to the README five-minute command. This removes pixels inside a spherical cap of radius 26°, centered 12° to the right and 48° below the cam0 forward direction. The mask follows the rig and includes some stationary scenery. It cannot track a moving subject. Keep this option off for other camera mounts until you check the six mask PNGs. It cannot retroactively change a staged rig.

Two separate tests used the same cone.

* **Raw MAX2, 68–92 seconds.** The new CLI ran twice at 512 pixels, 2 Hz, global mapping, 8 threads and 150 smoke-test updates. Both solved all 48 timestamps. Mean point error fell from 0.583 to 0.490 pixels. Displacements over four times the median fell from nine to zero. Direction changes above 90° fell from ten to zero.
* **Five-minute database replay.** A separate copy of the original COLMAP database discarded existing matches if either keypoint lay in the cone. This removed 43,246 of 545,373 verified correspondences, including 7,999 of 19,923 in the 70–90 second bins based on the earlier image. Pair geometries were retained. This replay differs from applying the CLI mask before feature extraction. Global mapping retained 600 timestamps, with six jumps reduced to one at 72.506 seconds and eight sharp turns reduced to two near the start. The largest displacement was 6.25× the median, down from 11.45×. No smoothing was applied. These heuristics do not measure absolute position accuracy.

## Same-pixel comparison

The filtered five-minute solution contained 46,570 points with a mean reprojection error of 0.457 pixels. Native training used this model, the original images and the CLI-generated directional masks for 9,000 updates. Both the original native repeat and the new renders were scored on the intersection of valid pixels, matching names by timestamp and view. This narrower scoring region changes the baseline from the sequential table.

| Views | Original | With mask | Higher with mask |
|---|---:|---:|---:|
| All 450 | 17.353 dB | 17.495 dB | 244 |
| 36 between 68 and 92 s | 16.279 dB | 15.485 dB | 13 |

The smoother trajectory did not consistently yield better renders. The cone removes training context near the rider, and sparse poses can still be inaccurate. The raw interval test and five-minute replay have different camera solutions. See [motion measurements](../benchmarks/motion-reference.json).
