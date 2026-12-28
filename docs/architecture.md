# Build plan and boundaries

1. Inspect the SDK and reference sources. Build the CPU configuration with a local FFmpeg development tree and C++20. Repeat with CUDA 12.8 targeting sm_89. Test the CLI, hardware inventory and per-stream inspection against ffprobe on the small native sample.
2. Only after that gate, regularize decoded presentation times and validate face placement and image format. Use the CPU implementation as an oracle for direct perspective sampling. Check native CUDA frames, pitch, format, ownership and event timing on the same samples.
3. Defer feature matching, fixed-rig SfM and training until stitched previews have an independent geometry reference. No substitute PLY. Future dependencies are candidates pending separate review.

## Dependency matrix

| Component | Pin | Role | Build policy |
|---|---|---|---|
| MSVC x64 | 14.39.33519 | C++20 | VS 2022 |
| CMake | 3.29.0 | Generate and test | local installation |
| FFmpeg | n8.1.4-49-gaa9f7a5289 | demux, HEVC, frame ownership, scaling | shared BtbN LGPL build, external cache |
| CUDA | 12.8.61 | NVDEC interop, compute, events, NVTX | optional separate binary |
| nlohmann JSON | 3.12.0 | structured reporting | vendored MIT header |

Treat local clips as read-only. Use one demuxer, two independent decoders and a bounded timestamp join. Stage results are invalid on decode errors. Stream inspection never assumes packet order equals display order.

## Implemented path

The CLI accepts local MOV-family files only. The H24 adapter checks firmware and stream geometry. Each decoder retains up to 24 queued reference-counted frames. Presentation times must increase after rescaling to microseconds. Pairing rejects offsets at or above half a nominal frame, dropping the earlier frame. Both decoders drain on EOF. A timestamp selects the first eligible pair at or after its target time.

The shared projection header implements inverse rays, equiangular coordinates, duplicate-band blending, bilinear chroma and luma sampling, and BT.709 RGB conversion. The CPU implementation partitions rows across worker threads. CUDA shares the current context with FFmpeg and samples pitched NV12 surfaces directly. A stream fence before reuse keeps frame references alive through the output copy. Kernels write a reusable device buffer. Only diagnostic RGB outputs are explicitly downloaded by the projector. FFmpeg can perform internal copies. Future reconstruction can consume GPU views before download.

## Native perspective training

NativeTrainer and SpirulaReference implement IGaussianTrainer. The native adapter in src/native.cpp owns the staged rig, shuffle, normalization, refinement, checkpoints and export. The gs::Engine interface separates tiled OpenMP and CUDA execution. Both share the mathematical primitives in include/splatter360/gaussian.hpp. CPU sorts each tile independently. CUDA uses CUB for inclusive scan and stable radix sorting of positive-depth float bits under the tile ID. The GPU retains image and optimizer buffers between steps. Tile workload readback, event timing and host refinement synchronize execution. See [native training](native.md).
