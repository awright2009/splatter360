# Splatter360 0.7.2 • Windows development build

[Offline visual-inertial odometry, usage and results](docs/vio.md)

[0.7.1 options, experiments, PlyReduce and PlyTiles](docs/training71.md)

[0.7 training settings and comparison](docs/training70.md) · [GPS, UTC, IMU and georeferencing](docs/telemetry.md)

External models are opt-in. Download your own weights and enable them with --sam3, --depth-anything or --yolo. Native training works without Python or model downloads.

[Depth, normals and class IDs](docs/geometry.md) · [Training comparison with Graphdeco](docs/graphdeco-comparison.md) · [PlyView controls](plyview/README.md)

The desktop package includes [PlyView](plyview/README.md). Run `bin/PlyView.exe scene.ply` or drag a PLY onto the Windows viewer. The Linux X11/GLX viewer also builds independently with `cmake -S plyview -B build/view && cmake --build build/view`. Both share a renderer, camera and PLY loader. The new viewer does not change training.

Use `--background-splats 16384` for an optional [distant color layer](docs/background.md) on native CPU or CUDA.

Inspect native MAX2 recordings and render camera-relative diagnostic views locally. Specification v0.4 milestones 1 and 2 and the first milestone 3 perspective reconstruction workflow are implemented for the tested mode. Milestone 4 adds [reference Gaussian training](docs/milestone4.md) and verified binary PLY export with a separately installed trainer.

[Milestone 5](docs/native.md) adds offline native CUDA and OpenMP CPU training, resumable checkpoints and SH3 PLY export. Use a fresh output name on each run. For the packaged Windows build, extract colmap421.zip to colmap421 first.

~~~powershell
.\bin\splatter360.exe -i G:\100GOPRO\GS010019.360 -o street.ply --trainer native --device cuda --colmap .\colmap421\bin\colmap.exe --duration 8 --fps 2 --view-size 768
~~~

Use --device cpu for native CPU training. A configured SPLATTER360_TRAINER selects the external reference unless overridden by --trainer native. A staged --from-rig run defaults to native. Building requires C++ OpenMP support and the Windows programs require the Visual C++ x64 runtime with VCOMP140.

## One-minute performance test

See [the 60-second comparison](docs/minute.md) for matched reference results. Use a fresh output path. On the tested street recording this command samples 120 timestamps.

~~~powershell
.\bin\splatter360.exe -i G:\100GOPRO\GS010019.360 -o minute.ply --colmap .\colmap421\bin\colmap.exe --trainer native --duration 60 --fixed --fps 2 --device cuda --view-size 768 --iterations 9000 --max-gaussians 200000 --cache-mib 2048
~~~

For long routes, try [global mapping](docs/five-minute.md) if the default incremental mapper splits the scene. Review the path diagnostics before trusting a continuous trajectory. A 4,096 MiB target cache fits all 3,150 training images in this example.

~~~powershell
.\bin\splatter360.exe -i G:\100GOPRO\GS010019.360 -o five.ply --colmap .\colmap421\bin\colmap.exe --mapper global --trainer native --duration 300 --fixed --fps 2 --device cuda --view-size 512 --sfm-size 512 --iterations 9000 --max-gaussians 200000 --cache-mib 4096 --threads 12
~~~

[Optional SAM 3 masking](docs/sam3.md) excludes prompted objects per frame using local weights before mapping and training.

Use `--exclude-cone YAW PITCH RADIUS` on a new dataset to mask a rider or camera mount. Values are degrees relative to the camera rig. Positive yaw points right from cam0 and positive pitch points up. For this bicycle recording, try `--exclude-cone 12 -48 26` alongside the existing nadir mask. Inspect the generated mask PNGs for your mounting angle. The option is disabled by default. See [motion experiments](docs/motion.md).

Use --profile for profile.csv alongside report.json in the native work directory. On a video input this also reads the entire recording to compute the input hash. --from-rig skips that video hash and verifies checkpoint compatibility using the staged files. Use a 0.6.x checkpoint with this version. The staged input from 0.5.x can be reused.

## Quick start

Extract the Windows archive first. Run these commands in PowerShell from its Splatter360 folder. Keep the shared DLLs beside both programs. Use splatter360-cpu.exe for the standalone CPU build. The CUDA build targets the RTX 4090 and supports CPU execution with --device cpu. Explicit CUDA requests fail if unavailable. Auto can fall back to CPU during initialization.

~~~powershell
.\bin\splatter360.exe -i G:\100GOPRO\GS010020.360 --inspect --work-dir report
.\bin\splatter360.exe -i G:\100GOPRO\GS010020.360 --device cuda --preview-dir frames --view-size 512 --duration 4 --fps 2 --profile
~~~

The first command saves report/report.json. Both print JSON to stdout and diagnostics to stderr. --progress-json makes the final record compact. --profile adds a separate SHA-256 pass over the **whole file**, even for a short interval. Omit it when quickly inspecting large clips. Existing output files require --overwrite. Use a fresh directory per clip. Failed or interrupted jobs can leave partial outputs.

Without --duration the preview selects one synchronized pair at or after --start in seconds. Seeking currently decodes from the beginning. Each timestamp produces one 2:1 equirectangular panorama and six 100° square perspective images in binary RGB PPM. The filename contains the first track's PTS in microseconds. Six-view order is forward, right, back, left, up, down. Twelve views use four yaw angles at each pitch of −45°, 0°, +45°. The coordinates are camera relative. No horizon stabilization or GPS processing is applied.

| --quality | --views | --view-size | --fps |
|---|---:|---:|---:|
| draft | 6 | 768 | 1 |
| balanced (default) | 6 | 1536 | 2 |
| high | 12 | 1920 | 4 |

Override any individual setting. At 512 pixels, six views plus panorama use 6 MiB per timestamp. Keep intervals short. Read [inspection notes](docs/inspection.md) before treating the geometry as calibrated.

## Sparse reconstruction

In the Windows bundle, extract the included COLMAP archive once. Keep its bin and plugins folders together. The executable is optional for inspection, previews and dataset-only export.

~~~powershell
if ((Get-FileHash colmap421.zip).Hash -ne (Get-Content dependencies.lock.json -Raw | ConvertFrom-Json).colmap.sha256) { throw 'COLMAP checksum mismatch' }
Expand-Archive colmap421.zip -DestinationPath colmap421
.\bin\splatter360.exe -i G:\100GOPRO\GS010019.360 --dataset-dir street --colmap .\colmap421\bin\colmap.exe --device cuda --duration 8 --fps 2 --view-size 768
~~~

Use a new empty destination for every run. Choose --device cpu for software decode and CPU SIFT. Omit --colmap for dataset preparation alone. Explicit --duration and six views are required for datasets. --quality high needs an explicit --views 6. --sfm-size limits the feature extraction resolution to at most the view size. --adaptive is on by default. --no-adaptive selects fixed sampling. --nadir 36 and --seam 2 set mask half-angles in degrees. --ba ceres and --sfm perspective are the current validated choices. Only pass a trusted executable to --colmap.

Open street/sparse-points.ply in a point-cloud viewer, or import street/sparse/0 into COLMAP with street/images. The text version is in street/model. See street/report.json for camera centers in timestamp order, parallax and timing. Failed jobs can leave artifacts and per-stage logs for diagnosis. Disconnected or weak reconstructions are rejected. See [reconstruction notes](docs/reconstruction.md) for tests, limits and the coordinate convention.

## Rebuild

From the source folder with CMake 3.25+, Visual Studio 2022 C++ x64 and optionally CUDA 12.8 with VS integration. The offline source bundle contains the exact FFmpeg SDK archive. No downloads occur in the build.

~~~powershell
$pin = (Get-Content dependencies.lock.json -Raw | ConvertFrom-Json).ffmpeg
if ((Get-FileHash sdk.zip).Hash -ne $pin.sha256) { throw 'SDK checksum mismatch' }
Expand-Archive sdk.zip -DestinationPath out/sdk -Force
$env:FFMPEG_ROOT = (Get-Item out/sdk/*/include).Parent.FullName
foreach ($p in 'windows-cpu','windows-cuda') {
    cmake --preset $p
    cmake --build --preset $p --parallel 4
    ctest --preset $p
}
~~~

The Windows source ZIP includes the GLEW 2.1 SDK subset for the viewer. For a Git build set GLEW_ROOT to the extracted Windows GLEW SDK. Linux needs X11, OpenGL, GLX and GLEW development libraries. Pass `-DS360_PLYVIEW=OFF` to CMake for a headless trainer. The full build installs both programs into bin.

For a Git checkout, supply sdk.zip separately using the FFmpeg version and checksum in dependencies.lock.json. Use just windows-cpu without CUDA. Linux presets linux-cpu and linux-cuda require Ninja, C++20, pkg-config and development libraries for FFmpeg 8.1 with CUDA support for hardware decoding. Only the standalone viewer has been tested on Linux (Ubuntu 24.04 with Mesa).

## Local integration checks

Run from the project root after both builds. Only these test scripts require Python 3.10+ and the pixel comparison requires NumPy. Use the original three-file sample directory. The tests overwrite dedicated scratch output under out and measurement JSON under benchmarks.

~~~powershell
foreach ($d in 'cpu','cuda') {
    python tests/verify.py build/windows-$d/Release/splatter360.exe "$env:FFMPEG_ROOT/bin/ffprobe.exe" G:/100GOPRO/GS010020.360 $d
}
python tests/preview.py G:/100GOPRO/GS010020.360
python tests/outdoor.py G:/100GOPRO/GS020019.360
~~~

See [performance](docs/benchmarks.md), [architecture](docs/architecture.md), [Spirula](docs/spirula-review.md), [Aertak and PERF-GS](docs/aertak-review.md) and [third-party notices](THIRD_PARTY_NOTICES.md).