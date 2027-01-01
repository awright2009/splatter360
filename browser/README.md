# Splatter360 Web Lab

Open https://splatter360.awright2009.com/ or https://www.awright2009.com/splatter360/ and wait for Offline ready. Then disconnect and reload the same address to verify. Each origin has its own offline cache. Source media and results stay in browser memory. Save the PLY before leaving the page.

## Quick start

* Press Reconstruct for the built-in synthetic parallax example. Compare the first view and its Gaussian render. Open the downloaded binary PLY in PlyView.
* For a steady, moving GoPro MAX2 ride try 0.2 seconds, yaw 90 degrees, pitch 0, square FOV 65, 5 views at 320 px, stride 3. Choose an interval with a stationary textured scene and lateral camera travel. Adjust duration if the motion is too small or too large.
* For conventional video and ordered photos use a perspective camera. The browser crops the center square. Enter the angle of that square. Use evenly spaced exposures from a smooth path with fixed zoom. Avoid pans, static frames and moving foregrounds.

## Implementation and limits

The app seeks a short segment of constant-frame-rate dual HEVC 5888 × 1920 GoPro .360 media using MP4 sample tables, or uses browser-supported conventional videos and photos. WebCodecs HEVC support is required for MAX2. The decoder scales strips to 1472 × 480 before rectification using the native projection. One selected sector is reconstructed per run.

A dedicated worker combines VLFeat RootSIFT features and COLMAP’s brute-force matcher (quantized descriptors, bidirectional ratio and angular distance tests) with pyramidal forward/backward feature tracking. COLMAP's calibrated eight-point estimator, Sampson error and essential decomposition initialize endpoint poses. COLMAP triangulation provides two-view and multi-view landmark estimates. COLMAP LO-RANSAC selects endpoint inliers and fits intermediate cameras using COLMAP EPnP on 2D–3D correspondences. An EPnP solution replaces the interpolated pose only with at least 12 inliers, support from at least half the tracks and a lower truncated reprojection cost. The EPnP count shows how often that happened before joint refinement. A local Schur-complement bundle adjuster jointly fits landmarks and all poses with a fixed reference camera, fixed intrinsics and normalized baseline. Well-supported landmarks seed the trainer directly. A three-view inverse-depth sweep fills unoccupied cells. The displayed error is the square root of the mean Huber cost over fitted image observations at a one-pixel threshold. It measures the fit to the input, not accuracy on new views. Optional WebGPU computes patch costs for the sweep. CPU fallback uses the same depth range. The native C++ single-thread CPU trainer optimizes positions, covariance, opacity and DC color. The PLY uses relative units in first-camera coordinates with SH degree zero. No GPS or IMU is exported.

Experimental short-baseline mode has no full COLMAP rig mapper or Ceres backend, loop closure, VIO, neural masks, densification, higher SH bands, full spherical coverage or CUDA training. Smooth motion is an approximation. Repetitive textures, occlusion and lens errors can give unreliable geometry. Check other viewpoints.

## Build

The site/ directory contains prebuilt assets. Serve it on localhost or HTTPS. On Apache enable mod_headers and allow the bundled .htaccess overrides, or configure equivalent headers and application/wasm MIME type. No server processing is required.

From browser/ use an activated Emscripten 4.0.23 environment on Windows, set EIGEN_DIR to Eigen 3.4.0 and run build.cmd. Alternatively run the em++ line from the script in a shell with the corresponding include path. Increment the cache version in site/sw.js on asset changes.



## Embedded COLMAP

The project includes the selected COLMAP 4.2.1 sources from https://github.com/colmap/colmap/tree/bd1fcf654d2dd8fefa1466999c190a246f83f4b9 in third_party/colmap. The geometry translation unit retains upstream notices. It adapts type names, checks and includes for Eigen and C++20. VLFeat is the CPU SIFT implementation distributed there. The original license files are included with the source and website. No upstream checkout is needed to compile. To refresh, run python vendor.py PATH_TO_CLEAN_PINNED_CHECKOUT from browser/. This regenerates geometry.cpp, epnp.cpp, epnp.hpp, matching.hpp, robust.hpp, VLFeat and the browser license files. The single-thread LO-RANSAC build substitutes standard exceptions, the standard hash set and a single worker for the upstream logging, hash and thread helpers.

The browser worker needs no colmap executable. Desktop 0.7.3 can link the full COLMAP libraries directly. The browser uses selected algorithms from the same release and keeps its own track construction and bundle adjustment. The browser requires overlap between first and last images and support in all intermediate images. It does not yet support arbitrary-length trajectories.

## Regression test

Serve site/ from localhost. With Playwright installed, run node test.cjs http://localhost:8080/ from browser/. Set BROWSER_EXE to your Edge or Chromium path if needed. Optional remaining arguments are local MAX2 ride files with lateral motion 60 seconds into the clip. The test disconnects the browser before selecting files and checks CPU training, optional WebGPU depth, stationary rejection, reprojection errors and PLY payloads.
