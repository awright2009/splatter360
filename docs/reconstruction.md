# Perspective reconstruction • milestone 3 baseline

This is a local, single-command workflow with an explicit COLMAP executable. The [rig configuration](https://colmap.github.io/rigs.html) uses one folder per physical direction and identical timestamp filenames. Tests used COLMAP 4.2.1 (bd1fcf6) on Windows x64. No Python dependency at runtime.

## Method

* Demux and pair by presentation time. A fixed-rate candidate produces a 256×128 panorama. Average brightness, horizontal contrast and absolute luma difference from the last kept equatorial belt screen exposure, blur and near duplicates. The thumbnail uses the selected projection backend. Scoring is CPU based and cannot separate a pan from translation. The selection log records decisions, including rejected timestamps.
* Six 100° perspective directions share one center. Axes are right, down, forward. Image samples lie at (x+0.5,y+0.5), with principal point (W/2,W/2) and f=W/(2 tan 50°). COLMAP stores world-to-camera transforms using quaternion order w,x,y,z. For view i compose camera_from_rig[i] with rig_from_world. The reference sensor looks forward. Side and rear rotations invert the corresponding yaw, zenith and nadir invert pitch. No physical baseline is assumed.
* A configurable cone excludes the operator. A belt around the rig plane z=0 excludes uncertain stitching. Zero in the grayscale mask means ignore. Identical per-view masks are hard linked when supported. Edit a per-frame mask only after breaking its link. Masks remain in the dataset and are used by SIFT. PNG encoding runs in up to four concurrent jobs. Dataset write_ms measures enqueue and backpressure including drain, not cumulative worker time.
* Match same and neighboring directions within three previous samples, excluding opposites. Test same directions against frame zero beyond that window. This bounds candidate count linearly, with a simple start-of-route loop check. The mapper uses fixed intrinsics, fixed sensor poses and CPU Ceres. COLMAP subprocesses use direct argument passing and per-stage logs. Each stage has a 60-minute timeout. Parent peak RAM excludes subprocesses.
* Require one connected model, at least three complete rigs and 30 points. Check centers for agreement within 1e-6 reconstruction units. For each point take the largest acute angle from the first observation ray to the remaining rays. Require a median over 1°. This is a conservative quality screen. A dynamic subject can still create false parallax. Scale and world orientation remain arbitrary. No GPS alignment.

## Results

First eight seconds of GS010019.360 at 2 Hz, 768-pixel views. All 16 timestamps registered on both paths. Individual wall times include startup. Different SIFT implementations and mapper scheduling change point counts. These are smoke benchmarks, not controlled speedup estimates.

| Run | Preparation | Matching | Total | Points | Mean point error |
|---|---:|---:|---:|---:|---:|
| CPU, cpu768 | 4.75 s | 21.31 s | 57.37 s | 10,846 | 0.423 px |
| CUDA, final-rig | 2.73 s | 1.60 s | 33.44 s | 10,773 | 0.431 px |

The final GPU run verified 672 pairs with at least 15 inliers out of 1,332 candidates. Exhaustive pairing would have tested 4,560. Median first-ray parallax was 4.54°, mean track length 6.31. Mapping took 23.03 s. The preliminary road run used synchronous PNG writes and took 5.35 s for preparation versus 2.76 s in optimized. See benchmarks/*-rig.json.

An isolated bundle_adjuster comparison started from the same pilot sparse model each time. CPU Ceres took 1.657–1.766 s across three processes. The requested GPU runs explicitly logged CPU fallback for missing CUDA and cuDSS in Ceres. Caspar exited unsuccessfully. No actual GPU BA timing is available. CUDA SIFT extraction and matching were confirmed in the stage logs.

## Reproduction and limits

Run tests/rig.py with a completed dataset directory. This development check requires NumPy and Pillow. It independently checks rotations, common centers, focal parameters, masks, pair uniqueness and database inlier counts. tests/viewer.py takes the same directory and writes an offline viewer.html. tests/reference.py takes GS020019.360 and the existing GS010020_dataset folder and requires OpenCV and NumPy. It uses the first outdoor frame and saved Spirula manifest. Keep footage and derived geometry private.

Open work includes robust loop retrieval, GPU motion scoring, cache reuse and resume, experimental spherical mapping, a validated GPU BA build, long-route tests and Linux verification. Training and Gaussian export are outside this baseline.
One Windows GPU smoke test with --view-size 768 --sfm-size 512 produced multiple components on the same eight seconds and was rejected. Use 768 for both on this clip. This single run cannot distinguish the resolution effect from mapper initialization variability. The separate 512-pixel CPU result was obtained with both image and feature resolution at 512.
