# Splatter360 Web Lab

Open https://splatter360.awright2009.com/ or https://www.awright2009.com/splatter360/ and wait for Offline ready. Then disconnect and reload the same address to verify. Each origin has its own offline cache. Media stays on this device. Save single-window results before leaving the page. Streaming writes to your chosen local PLY file.

## Quick start

* Press Reconstruct for the built-in synthetic parallax example. Compare the first view and its Gaussian render. Open the downloaded binary PLY in PlyView.
* For a moving MAX2 recording start with 0.2 seconds, 5 timestamps, 320 px and stride 3. Six-camera mode uses the desktop rig's 100° faces with a shared center. Disable the rig to process a single perspective sector instead. Try yaw 90°, pitch 0° and FOV 65°.
* For longer MAX2 sequences in desktop Edge or Chrome, select consecutive .360 chapters in filename order. Check **Stream overlapping windows to PLY**. Enter a total duration or check **Continue to end of recording**. Set a short window with enough sideways travel and texture. Choose a new local .ply destination. Use **Finish after this window** to commit a shorter result. Cancel discards the pending write. If the picker is unavailable, use a single window.
* For a long trial use 192 px and stride 4. The minimum training budget per window is one iteration per face per timestamp. CPU processing can take substantially longer than the recorded duration. Test a short section first.
* For conventional video and ordered photos use a perspective camera. The browser crops the center square. Enter the angle of that square. Use evenly spaced exposures from a smooth path with fixed zoom. Avoid pans, static frames and moving foregrounds.

## Implementation and limits

MAX2 input requires constant-rate 5888 × 1920 dual HEVC tracks and local WebCodecs HEVC support. Frames are scaled to 1472 × 480 per strip before rectification. Per timestamp the six virtual cameras face forward, right, back, left, up and down. They share a single rigid pose. The color projection uses the same C++ code as desktop.

A worker builds RootSIFT matches and forward/backward flow tracks on each face. COLMAP LO-RANSAC selects an endpoint estimate from the most supported viable face. EPnP initializes intermediate poses where it improves on interpolation. COLMAP triangulation provides sparse points. Ceres Solver 2.2.0 jointly optimizes every supported face's reprojection residuals with one quaternion and translation per timestamp, fixed camera extrinsics and a Huber loss. The first pose and endpoint baseline length fix the coordinate gauge. The reported robust error is the square root of twice the Ceres cost per observation. The supported face count requires at least four accepted landmarks per face. Individual blank faces can lack tracks. The depth sweep runs on CPU or WebGPU per face. Training on all views runs in the native CPU trainer. Export is a binary SH0 PLY with relative scale.

Streaming advances by the timestamp count minus two. Each new window reuses both overlap frames and aligns its pose, scale and splat orientations to the last two camera poses of the previous window. Only one active chapter's sample tables and one window's training images are needed.

Streams of nine windows or more automatically look for earlier visits. A bounded reservoir of up to 512 keyframes keeps compact descriptors of triangulated landmarks. Four candidates at least eight windows back are checked using mutual SIFT matches and a robust 3D similarity fit. At least 12 inliers, a majority or half of matches, angular spread and conservative transform bounds are required. Accepted corrections are distributed along the intervening windows, then applied to centers, scales and orientations during final export. The status reports the accepted count. No server processing or uploads occur.

Allow extra origin-private browser storage approximately equal to the PLY size for the temporary copy. Normal completion and cancellation clean it up. A browser crash can leave temporary files. Each window adds a small transform and count to memory. Repetitive textures can create false matches and large drift may prevent verification.

This is a browser implementation built from COLMAP components and Ceres. It does not run the entire desktop incremental mapper or a global optimization across windows. Expect trajectory drift and redundant geometry in overlaps. Weak parallax, moving objects or cuts may stop a run. If overlap checks fail, try a shorter window. A failed run aborts pending output. Each window still needs first-to-last overlap. Streaming has no five-second duration cap. Disk capacity, decoder support, per-window memory, pose continuity and the 2,147,483,647 vertex portability limit apply. Conventional video and photo bursts remain single-window. No VIO, learned masks, GPS export or CUDA training runs here.

## Build

The site/ directory contains prebuilt assets. Serve it on localhost or HTTPS. On Apache enable mod_headers and allow the bundled .htaccess overrides, or configure equivalent headers and application/wasm MIME type. No server processing is required.

From browser/ in an activated Emscripten 4.0.23 PowerShell with CMake and Ninja, use Eigen 3.4.0 and the pinned Ceres source. Run these commands in the same shell. Increment the service worker cache version on asset changes.

~~~powershell
git clone --depth 1 --branch 2.2.0 https://github.com/ceres-solver/ceres-solver.git ../build/ceres-src
.\build-ceres.ps1 -Source ../build/ceres-src -Eigen C:\path\to\eigen-3.4.0
.\build.cmd
~~~



## Embedded COLMAP

The project includes the selected COLMAP 4.2.1 sources from https://github.com/colmap/colmap/tree/bd1fcf654d2dd8fefa1466999c190a246f83f4b9 in third_party/colmap. The geometry translation unit retains upstream notices. It adapts type names, checks and includes for Eigen and C++20. VLFeat is the CPU SIFT implementation distributed there. The original license files are included with the source and website. No upstream checkout is needed to compile. To refresh, run python vendor.py PATH_TO_CLEAN_PINNED_CHECKOUT from browser/. This regenerates geometry.cpp, epnp.cpp, epnp.hpp, matching.hpp, robust.hpp, VLFeat and the browser license files. The single-thread LO-RANSAC build substitutes standard exceptions, the standard hash set and a single worker for the upstream logging, hash and thread helpers.

The browser worker needs no colmap executable. Desktop 0.7.3 can link the full COLMAP libraries directly. The browser links selected algorithms from the same upstream revision with Ceres and a bounded sliding-window mapper.

## Regression test

Serve site/ from localhost. With Playwright installed, run node test.cjs http://localhost:8080/ from browser/. Set BROWSER_EXE to your Edge or Chromium path if needed. Optional remaining arguments are local MAX2 ride files with lateral motion 60 seconds into the clip. The test disconnects the browser before selecting files and checks CPU training, optional WebGPU depth, stationary rejection, reprojection errors and PLY payloads.

Use node stream-test.cjs http://localhost:8080/ INPUT.360 0.65 192 0.2 60 to test the local writer and verify PLY structure. The final four arguments are duration, resolution, window and start in seconds (except resolution in pixels). Append subsequent chapters to exercise a chapter boundary. The test uses an isolated browser file handle in place of the operating system dialog.
