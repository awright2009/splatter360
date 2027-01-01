# Third-party notices

Local evaluation build. FFmpeg shared libraries from [BtbN](https://github.com/BtbN/FFmpeg-Builds) are loaded dynamically and may be replaced with ABI-compatible builds. See [FFmpeg source](https://github.com/FFmpeg/FFmpeg/tree/aa9f7a5289), third_party/FFmpeg.LICENSE (LGPL v3), docs/ffmpeg-version.txt and dependencies.lock.json. The SDK archive contains binaries and headers. Before public redistribution assemble corresponding library sources, build recipes and all transitive notices.

[nlohmann/json](https://github.com/nlohmann/json/releases/tag/v3.12.0) is included under MIT in third_party/json.LICENSE. The CUDA variant links the NVIDIA CUDA runtime statically and uses NVTX from the installed toolkit, subject to NVIDIA toolkit terms. No NVIDIA driver is supplied. Reference project code, pretrained weights and private footage are excluded.
The embedded [COLMAP 4.2.1 release](https://github.com/colmap/colmap/releases/tag/4.2.1) is linked from conda-forge static libraries in the Windows build. See licenses/ for dependency notices. OpenImageIO also uses the dynamically linked FFmpeg 9.1.0 LGPL build. Review [COLMAP licensing](https://github.com/colmap/colmap/blob/4.2.1/COPYING.txt) and bundled dependency terms separately before distribution. No Spirula implementation is bundled.

## Optional reference trainer

[Spirula Studio](https://github.com/harry7557558/spirula-studio) runs as a separate executable acquired by the operator. See its GPLv3 license and component-specific LICENSES. No Spirula executable, source, weights or assets are distributed here.

## Native training

CUDA builds use the toolkit's CUB scan and radix sort primitives under the licenses included in NVIDIA CCCL. CPU parallelism uses the compiler OpenMP runtime. No third-party training kernels, model weights or research rasterizer source were copied. Optional development-only comparison tooling uses NumPy and OpenCV.

Windows PlyView uses GLEW 2.1.0. See bin/GLEW-LICENSE.txt in the binary package or third_party/glew/LICENSE.txt in the offline source package. Linux uses the system GLEW library.

