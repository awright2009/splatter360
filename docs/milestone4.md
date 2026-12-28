# Milestone 4 • End-to-end reference

Use the extracted Windows bundle, a supported MAX2 recording with translation and an NVIDIA GPU supporting CUDA and Vulkan. Extract colmap421.zip under colmap421. Separately extract the complete [Spirula Studio Windows Vulkan 2026.12.15 release](https://github.com/harry7557558/spirula-studio/releases) and check the archive against dependencies.lock.json. Keep its libraries and shader assets together. Splatter360 checks the executable digest. That check does not cover adjacent files.

~~~powershell
$env:SPLATTER360_COLMAP = (Resolve-Path .\colmap421\bin\colmap.exe).Path
$env:SPLATTER360_TRAINER = "$HOME\Downloads\spirula-2026.12.15-windows-vulkan-x86_64\spirula.exe"
.\bin\splatter360.exe -i G:\100GOPRO\GS010019.360 -o street.ply --duration 8 --fps 2 --view-size 768 --device cuda --iterations 3000 --max-gaussians 200000
~~~

Explicit --colmap EXE and --trainer EXE override those environment variables. Start with a short clip. Omitting --duration requests the remaining recording, which can exceed memory, disk space or the one-hour per-process timeout. Use six views. Device indices can differ across Vulkan and CUDA on multi-GPU systems. The CPU build supports independent preprocessing and reconstruction. Reference training requires a Vulkan GPU. The custom CUDA trainer and CPU training fallback are future work.

The adapter stages registered pinhole views and exclusion masks under street.ply.work/input, using hard links where possible. Treat them as immutable. Keep the final output outside this directory. Use a fresh --work-dir for repeat runs even with --overwrite. See trainer.log, report.json and results/run for diagnostics, checkpoint, target and rendered views. The headless trainer uses the reconstructed coordinate frame with arbitrary scale and no automatic reorientation. It seeds from sparse geometry. The output is a binary little-endian 3D Gaussian PLY with degree-three spherical harmonics. Publication checks completion, evaluation counts, vertex layout, finite attributes, unit rotations, length and the staged copy checksum. An invalid training result exits with code 6.

## Baseline

One local RTX 4090 run at 768 square pixels per view used NVDEC, CUDA projection and CUDA SIFT, CPU bundle adjustment and Vulkan training. All 16 timestamps registered with 10,767 sparse points. Starting at zero-based index four, every eighth registered timestamp is excluded from photometric training in all six directions. For four to seven poses only the middle pose is excluded. Geometry estimation sees the entire clip. This tests rendering between nearby poses and does not measure independent localization.

The 3,000-step run fitted 64,051 Gaussians to 84 training views. Across 12 evaluation views, uncorrected masked PSNR averaged 21.79 dB and masked SSIM averaged 0.741. Including excluded pixels gives 21.51 dB and 0.727. The street and sidewalk remain recognizable. Branches blur, grass shows streaks and moving foreground content leaves artifacts. A separate 200-step pilot on the same interval scored 14.51 dB masked PSNR with a different reconstruction and cap. These are observations from individual runs.

Total time was 76.98 s including 21.23 s mapping and 41.77 s in the trainer process (38.48 s reported training). Startup, shader caches and concurrent compilation can affect timing. Peak memory in the main report excludes child processes and VRAM. See [measurement](../benchmarks/street-reference.json).