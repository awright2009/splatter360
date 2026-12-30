# PlyView

PlyView opens PLY point clouds, polygon meshes and Gaussian splats with directional color through degree 3. Both platforms use the same OpenGL 4.4 renderer, PLY reader and camera. The Windows interface uses WinMain, WGL and glew32. Linux uses X11, GLX and GLEW, including XWayland sessions that provide GLX.

Gaussian PLY files can contain up to 9 million splats, subject to the GPU storage block limit and available memory. Each splat needs a 220-byte shader record plus vertex and sorting buffers.

## Run

On Windows keep glew32.dll beside PlyView.exe. Press O for the file dialog, drag a PLY onto the viewer or launch `bin\PlyView.exe "scene.ply"` from the unpacked Splatter360 folder.

On Linux pass a PLY path at launch, for example `./PlyView "/path/to/scene.ply"`. Right-click or press Tab to open the controls. Click a setting repeatedly to cycle its values. Click outside or press Escape to close.

| Action | Windows and Linux |
|---|---|
| Capture or release mouse look | Left click |
| Release mouse | Esc |
| Move forward, back, left, right | WASD or arrow keys |
| Rise or descend | Enter or Shift |
| Double, halve, reset scale around scene center | +, -, 1 |
| Slower or faster travel | [ or ] |
| Frame scene | Home |
| Move to the mean position of all vertices, preserving orientation | End |
| Previous or next saved camera | Page Up or Page Down |
| Nearest camera one minute earlier or later, stopping at either end | Ctrl + Page Up or Ctrl + Page Down |

Windows uses the Up, Forward, Handedness and View menus. Linux also has U and F to cycle signed axes, H to switch handedness, 0 for automatic display, P for points, M for mesh, G for Gaussians, C for directional color and Q to quit. Parallel axes are excluded. Axis changes keep your position in splat scenes. Each frame starts at least 8 ms after the previous frame.

A neighboring `scene.ply.views` text file optionally lists one pose per line in PLY coordinates. Each row contains seconds, eye XYZ, forward XYZ and up XYZ separated by spaces. Gaussian scenes start at the arithmetic mean of all splat positions, including background splats. The closest saved camera supplies the initial orientation. Without saved cameras the default is −Y up and −Z forward. For routes that bend around empty space, use Page Up or Page Down to move onto the recorded path. Meshes and ordinary point clouds retain the middle camera or whole-scene view. A fixed lens can give different framing from the capture.

The reader supports ASCII and both binary byte orders. Triangulate concave polygons first. Large splat models must fit the GPU storage block limit.

## Build just the viewer

Run these commands from the Splatter360 source root. No FFmpeg, COLMAP or CUDA toolkit is needed.

### Linux

On Ubuntu 24.04 install the development packages and build with a C++20 compiler.

    sudo apt install build-essential cmake libx11-dev libgl1-mesa-dev libglew-dev
    cmake -S plyview -B build/view -DCMAKE_BUILD_TYPE=Release
    cmake --build build/view -j
    ctest --test-dir build/view --output-on-failure
    ./build/view/PlyView scene.ply

For a virtual display test, install xvfb and xauth, then run `xvfb-run -a ./build/view/PlyView --smoke scene.ply`. This writes preview.ppm. Software rendering requires Mesa with OpenGL 4.4 or later.

### Windows

Use VS 2022 x64. The packaged source detects the bundled GLEW SDK. For a checkout pass `-DGLEW_ROOT=C:/path/to/glew-2.1.0` when configuring.

    cmake -S plyview -B build/view -A x64
    cmake --build build/view --config Release
    ctest --test-dir build/view -C Release --output-on-failure
    cmake --install build/view --config Release --prefix bin

Run `bin\PlyView.exe --smoke scene.ply` in a writable directory to produce preview.bmp or smoke-error.txt.
