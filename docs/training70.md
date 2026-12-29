# Native training in 0.7.0

Use fresh checkpoints. This version saves per-view exposure and density statistics with the scene checksum. Older checkpoints are incompatible.

* With --geometry, sparse training observations provide a masked, alpha-composited inverse-depth objective. Accepted local outdoor depth maps fill unobserved cells. The 96 × 96 grid covers up to 144 training views. The relative L1 term includes occlusion and the derivative of reciprocal camera depth. --depth-loss 0.025 sets the initial weight. It decays exponentially to one tenth. --depth-loss 0 disables this gradient and retains geometry checks.
* --enhanced selects overlapping, mask-normalized 11 × 11 Gaussian SSIM (σ 1.5) with 0.8 L1 and 0.2 structural loss. The CPU and CUDA paths share the separable forward and reverse math. A bounded RGB gain and offset fit per training view uses damped ridge regression. Held-out frames receive no exposure fit.
* This preset also enables covariance-filter opacity compensation and its gradient, per-contributor sparse Adam with local update counts, projected radius and opacity contribution history, and a two-view requirement for growth. Statistics reset each density interval. During the first 65% of training, every 3,000 steps foreground opacity above 1% is capped at 1% and its optimizer moments cleared. --reset-interval 0 selects the preset without resets.
* Training and native evaluation apply the enhanced filter. Other viewers may render PLY files differently. Normal and label export follow the [geometry options](geometry.md). Model weights remain separate and optional.

## Two MAX2 sections

Both runs used the same poses, foreground masks, staged local outdoor depth predictions, 172,000 splat budget including 8,192 background anchors, and five withheld timestamps with six faces each. The local benchmark adapter read cached RGB and used 736, 1472 and 2944 pixel faces in sequence. The packaged CLI uses its normal single-resolution input. Street ran 5,130 steps and Trail ran 6,840. Each cell gives masked PSNR in dB and a count of possible floaters.

| Configuration | Street | Trail |
|---|---:|---:|
| 0.6.8 metric geometry | 23.62 / 37 | 18.76 / 167 |
| 0.7 depth gradient | 23.69 / 31 | 18.72 / 278 |
| 0.7 enhanced with depth | 22.57 / 23 | 18.45 / 233 |
| Enhanced with depth, resets disabled | 22.48 / 29 | 18.42 / 395 |

The screen flags foreground splats above 20% opacity with maximum standard deviation exceeding 1% of camera depth that appear closer than 65% of estimated depth on at least two withheld timestamps. Real objects and occluded surfaces can trigger it. The same prediction model supplied training and evaluation estimates. Scores represent one run per configuration. Street favored depth alone for PSNR. Trail favored the prior baseline for both measures. Keep enhanced training optional.
