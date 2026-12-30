# Offline visual-inertial odometry in 0.7.2

Use --vio to refine a MAX2 rig with a fixed COLMAP landmark map before native Gaussian training. The estimator uses both accelerometer and gyro samples. It needs a registered starting pose for each training capture. It cannot initialize a map from raw video alone, recover unregistered timestamps or replace COLMAP. It runs as a CPU batch step before the CPU or CUDA trainer. The option defaults to off.

## Usage

For a new recording, include --vio with the normal native command. For example, with colmap.exe available locally, run the following from the extracted package.

    bin\splatter360.exe -i ride.360 -o ride.ply --colmap colmap421\bin\colmap.exe --device cuda --duration 20 --fps 2 --view-size 1536 --vio --geometry

For a previously staged native rig, pass the original chapters in capture order. The timestamps in image filenames must use the same origin as the first chapter. A sparse model with stripped POINTS2D rows needs its original observations restored.

    bin\splatter360.exe -i staged-rig --from-rig -o fitted.ply --vio --sensor-video first.360 --sensor-video second.360 --device cuda

--vio and --gyro-align are mutually exclusive. Add --motion explicitly to combine motion weighting with --vio. The estimator uses no GPS fixes. Raw GPS and IMU CSV exports remain independently opt-in via --gps and --imu on video input. The normal camera track remains in local coordinates. Pose corrections participate in the checkpoint identity.

## Method and limits

1. Read timed ZXY ACCL and GYRO samples from GPMF with packet timestamps and durations. For the tested MAX2, convert to camera-body angular velocity and specific force as (−second, −first, −third) after scaling. The model assumes colocated optical and inertial centers, synchronized packet time, and one pose per capture. No rolling-shutter or stabilization model is fitted.
2. Use training timestamps only. Reserve every fifth landmark ID by remainder for a validation check. The initial COLMAP map and poses already saw those landmarks. This validation tests the proposed refinement and cannot establish absolute pose accuracy.
3. With fewer than 20 fit observations, search the previous and next training capture for mapped patches. Require textured, unmasked 7×7 samples, a distinctive normalized correlation peak and a reverse match. No evaluation images or validation landmarks supply matches.
4. Integrate angular rate and specific force at interval midpoints. Initialize scale and gravity from differences between adjacent visual velocities and preintegrated inertial data. Jointly fit each orientation, center, velocity and both three-axis biases, plus shared gravity and positive scale. Apply robust pinhole and inertial residuals, bias random walks and weak pose priors. Six Gauss-Newton passes eliminate consecutive 15-variable blocks and then back-substitute. Storage grows linearly with track length and observation count.
5. Require lower validation RMS and bounded changes (<0.25 m and <0.025 radians), gravity and biases. Apply a common correction to all faces at each accepted capture. The PLY retains the original coordinate system. The scale estimate is diagnostic. Use a separately fitted georeference for tiling.

Read training.vio in report.json. Check applied and decision or reason first. before_px and candidate_px are clipped RMS reprojection errors at the input face resolution. The objective uses a 384-pixel reference width and caps validation residuals at five reference pixels. recovered_matches counts patch correspondences, including matches from two neighbors. A candidate may be rejected. The original poses remain available when a fit is rejected, motion is insufficient, or sample coverage fails. Invalid inputs or unreadable sensor files can still fail a run. Supply 8 to 20,000 training timestamps with successive gaps under 1.51 seconds. Sensor packet gaps, other camera axes and visual intervals outside these limits require separate preprocessing.

## Validation

The analytic trajectory test includes sensor bias, one visually missing update, perturbed poses and known metric scale. It recovered 7.0134 m per unit against 7.0, with maximum position error 1.44 mm. Tests also cover a translated masked patch, no excitation, no observations and missing accelerometer data.

The MAX2 trial used two six-face sequences at 384 pixels, 3,000 CUDA steps and sparse depth supervision. With intact tracks, both proposed updates increased validation error slightly and were discarded. Estimated scale was 82.27 and 129.79 m per unit. Separate GPS fits gave 85.13 and 137.13. Both routes were nearly linear, so GPS orientation was weakly constrained.

For a controlled failure, remove all fit observations at five Street and six Trail captures and rotate the starting poses there by 0.008 radians. Keep the withheld observations for scoring.

| Sequence | Recovered matches | RMS before → after, px | Masked PSNR before → after, dB | Masked SSIM before → after |
|---|---:|---:|---:|---:|
| Street | 2,067 | 0.705 → 0.357 | 23.74 → 24.31 | 0.76059 → 0.76199 |
| Trail | 464 | 0.660 → 0.501 | 19.03 → 18.91 | 0.36575 → 0.36694 |

These are single runs. The recovery combines image matching and IMU constraints. The ablation without patch recovery failed the acceptance test on both clips. Better reprojection did not consistently improve rendering. Leave VIO optional.

At 2,944 pixels per face, each short section used 19 training captures and one evaluation capture. Both retained the original poses. Street validation RMS changed from 2.709 to 2.713 pixels and Trail from 4.007 to 4.034 pixels. These sections use different time spans from the 384-pixel tests.
