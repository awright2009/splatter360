# Native MAX2 inspection • H24-5888-v2

| File | Bytes | Container seconds | Frames per video track |
|---|---:|---:|---:|
| GS010020.360 | 18,906,906 | 3.336667 | 100 |
| GS020019.360 | 7,088,691,041 | 670.250667 | 20,087 |
| GS010019.360 | 11,518,160,638 | 1089.088 | 32,640 |

CPU and CUDA inspection matched ffprobe on all three for checked fields in tests/verify.py. Both use the same underlying FFmpeg build. The full small clip decoded successfully on both paths. The longer clips were sampled only. See benchmarks for per-stream JSON. Small clip SHA-256 is b62fa9b7d6d086cc12813a4837a71967b9a0e5ba95108f8410d0ee24108a314d.

## Observations

H24.02.01.34.00 files contain two 5888×1920 HEVC Main tracks at indices 0 and 4, IDs 1 and 5, with full-range 8-bit BT.709 4:2:0 and left chroma. Both start at zero, with time base 1/30000 and rate 30000/1001. Other tracks include AAC, timecode, gpmd telemetry and in24 audio. Preserve display matrices in JSON. A degenerate matrix gives no usable rotation. These tests do not establish behavior on other modes, firmware families, HDR, stabilized exports or different packing.

## Geometry inference

The candidate equiangular cubemap has 1920-pixel faces. Luma discontinuities near columns 992 and 4896 and a 64-pixel offset peak in all four outer bands of GS020019 support a centered overlap. Near-field content made the other clips less conclusive. The renderer blends both copies over the overlap. In forward coordinates +x right, +y down and +z forward, strip 0 runs left, forward, right. Strip 1 runs down, rear, up with rotated texture coordinates. Visual checks on trees and buildings exposed a reversed upper face that CPU versus GPU parity alone missed. The geometry test checks the axes, packed coordinates, pole-to-rear edges and panoramic bounds.

The panorama and perspective views share the same ray mapping. Relative orientation now looks continuous in the sampled outdoor frame. The independent Spirula check uses the first GS020019 frame, the 10 camera rotations and 1088-pixel focal length in the existing export manifest. tests/reference.py resamples a 3840×1920 CPU panorama with those pinholes and compares both images at 512×512 per view. RGB correlations span 0.989–0.999 and mean absolute channel differences span 1.20–5.77 on a 0–255 scale. The JPEG and resampling steps affect pixel differences. This checks visual orientation and correspondence, with no fitted alignment. A calibrated target would be needed for absolute accuracy. Close-range parallax, subpixel seam placement, optical calibration and physical camera alignment remain uncertain. Do not use this as a metric camera model yet.