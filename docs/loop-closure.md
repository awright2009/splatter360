# Loop closure for segmented desktop rides

When two passes share sparse COLMAP points but their trained blocks were independently fitted to a metric path, the final merge can pull them apart. These offline Python tools correct block similarities and rebuild the route from the original SH3 blocks. They do not change the sparse model or train new Gaussians.

## Automatic operation

New desktop dataset builds search normalized panoramic thumbnails across four headings for earlier scenes at least eight samples apart. Up to two time-separated candidates per frame join the existing temporal and first-frame pairs. COLMAP verifies them before mapping and bundle adjustment. The report's `revisit_candidate_pairs` counts proposed image pairs, not verified closures. Existing staged rigs keep their original matches.

For a segmented ride, run `python src/merge_graph.py ride/scene/route.ply ride/scene/closed.ply`. This computes the block graph automatically from the parent of the scene directory. Use `--ride PATH` for another workspace. A lack of supported loops leaves original transforms intact. Invalid input or excessive corrections stop the merge. The two-step inspection workflow below remains available.

## Required inputs

Use Python 3.11+ with NumPy and opencv-python. The tools target the multi-block route workspace. A standalone exported PLY lacks the tracks, timestamps and block ownership required here.

- `ride/poses.npy` contains timestamped camera positions in the shared reconstruction frame.
- `ride/rig/database.db` is a closed and checkpointed COLMAP database. Image stems end with a dash and a timestamp in microseconds.
- `ride/rig/model/points3D.txt` is the text export for those same image IDs.
- `scene/route.ply.views` has ten whitespace-separated columns per line (seconds, XYZ in meters, forward XYZ, up XYZ). The neighboring `route.csv` begins with the column names emitted by merge_graph.py. Blocks must be ordered, contiguous in the view list and numbered from zero.
- `scene/block00.ply`, `block01.ply`, etc. must be the original local-frame binary little-endian 62-float SH3 blocks with 8,192 background splats first. Use `--background N` for a different positive count of at least three. Optional per-block .ply.views files supply alternate local poses in the same coordinate system.

## Run from the repository root

```sh
python tests/test_route_graph.py
python src/loop_closure.py ride scene/route.ply scene/graph.npz
python src/merge_graph.py scene/route.ply scene/graph.npz scene/closed.ply
```

Use new output names. Keep the PLY, .ply.views and CSV together. Allow enough free space for approximately two output PLYs during fusion. The NPZ contains original and aligned 4×3 matrices acting on homogeneous row vectors plus the original block metadata. Pair it only with its source scene.

## Interpreting results

The graph recovers each original similarity from synchronized camera positions and the recorded block scale. It uses shared tracks with at most 1.5 px reprojection error, reserves every fifth point ID across all edges, requires at least 30 usable training landmarks per edge, and caps each edge at 500 samples. The robust least squares fit balances these correspondences with weak pose priors and temporal constraints across cuts. At cuts exceeding 0.2 raw reconstruction units it preserves the previous displacement. This threshold assumes the original ride calibration. Review it for other sparse model scales. Dense normal equations are intended for tens to hundreds of sections.

Check median 3D, absolute vertical and 90th percentile discrepancies before merging. These compare the same sparse points under different block transforms. Held-out points were excluded from the graph fit but may have participated in COLMAP. This measures internal consistency only. Inspect the merged route for seams, especially at missing frames or crossings. The merge assigns each foreground splat to its nearest camera section, filters opacity and scale, rotates normals, quaternions and spherical harmonics, then combines the background colors. Approximate nearest neighbors can slightly vary across runs.

The graph requires verified shared landmarks. It cannot discover previously unmatched areas, fix drift within a block, or replace missing camera poses. It does not consume raw IMU or GPS logs and is separate from the browser pipeline.
