# Desktop reconstruction in 0.7.3

Keep the entire bin directory together. The Windows package includes the COLMAP 4.2.1 reconstruction libraries and runtime dependencies. An NVIDIA driver is required for GPU acceleration. No network, conda installation or separate colmap.exe is required for normal reconstruction.

~~~powershell
.\bin\splatter360.exe --version
.\bin\splatter360.exe -i G:\100GOPRO\GS010019.360 -o ride.ply --duration 8 --fps 2 --view-size 768 --device cuda --colmap embedded
~~~

Use --device cpu for CPU processing. Choose a fresh output name. The default mapper is incremental. Use --mapper global for joint mapping. With -o the precedence is --colmap, SPLATTER360_COLMAP, then the embedded backend. With --dataset-dir alone the program exports views only. Add --colmap embedded to reconstruct those views. The report.json field sfm.backend records the choice. Use --from-rig to bypass reconstruction.

Splatter360 starts a fresh copy of itself for each operation to isolate cancellation, logging and upstream process state. The internal --s360-sfm dispatcher invokes the linked feature extractor, match importer, incremental or global mapper and model converter. Rig configuration uses the database and scene APIs directly. The browser build still uses a smaller WebAssembly implementation. Expect different output from the two solvers.

## Building the Windows release

Use an x64 Visual Studio 2022 developer PowerShell with CMake, Git, micromamba, a recent MSVC v143 toolset, CUDA Toolkit (tested with 12.8), the shared FFmpeg 8.1 SDK and GLEW 2.1.0. Use a short dependency path and enable long paths on Windows. Set FFMPEG_ROOT and GLEW_ROOT to the extracted SDK roots. Run from the source root.

~~~powershell
$prefix = 'C:\s360deps'
micromamba create -y -p $prefix -c conda-forge 'colmap=4.2.1=cuda_129lgpl_hf7389e5_11' 'cuda-version=12.9' 'ffmpeg=9.1.0=lgpl_hede6359_604' 'eigen' 'libboost-headers=1.90.0' 'libcblas=3.11.0=*_mkl' 'liblapack=3.11.0=*_mkl'
cmake -S . -B build/embedded -G 'Visual Studio 17 2022' -A x64 -DS360_EMBED_COLMAP=ON -DS360_CUDA=ON "-DS360_COLMAP_PREFIX=$prefix" "-DGLEW_ROOT=$env:GLEW_ROOT"
cmake --build build/embedded --config Release -j 4
.\cmake\StageWindows.ps1 -Prefix $prefix -Bin build/embedded/Release
ctest --test-dir build/embedded -C Release --output-on-failure
cmake --install build/embedded --config Release --prefix dist
.\cmake\StageWindows.ps1 -Prefix $prefix -Bin dist/bin
~~~

These are build guidelines. The test machine required manually extracting missing development files from conda packages and supplying -DS360_MSVC_RUNTIME_LIB with the full path to the 14.44.35207 x64 msvcprt.lib while using the 14.39 compiler. The static entry points are pinned to [COLMAP 4.2.1](https://github.com/colmap/colmap/releases/tag/4.2.1). Recheck the declarations, runtime imports and rig API when changing versions. Without S360_EMBED_COLMAP the legacy build expects an external backend.

Run tests/embedded-smoke.ps1 with a moving MAX2 clip to exercise the actual matcher, BLAS dispatch and reconstruction. MKL runs sequentially inside each Windows SfM worker to avoid an incompatible Intel threading import with LLVM OpenMP. COLMAP worker parallelism is controlled by --threads.

The package is for local evaluation. Include all dependency licenses and review redistribution requirements before publishing.
