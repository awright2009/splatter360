@echo off
setlocal
cd /d "%~dp0"
if not defined EIGEN_DIR set "EIGEN_DIR=..\..\..\work\eigen-3.4.0"
if not defined EMSDK call ..\..\..\work\emsdk\emsdk_env.bat
if not defined CERES_SRC set "CERES_SRC=..\..\..\work\wasmceres"
if not defined CERES_BUILD set "CERES_BUILD=..\..\..\work\wcbuild"
set "VL=../third_party/colmap/VLFeat"
set "OBJ=../build/browser"
if not exist "%OBJ%" mkdir "%OBJ%"
set "BASE=-O3 -DNDEBUG -msimd128 -DVL_DISABLE_AVX -DVL_DISABLE_SSE2 -DVL_DISABLE_OPENMP"
set "CPP=%BASE% -std=c++20 -fexceptions -I../third_party -I../include -DEIGEN_DONT_VECTORIZE"
if "%1"=="relink" goto link
for %%f in (sift generic random host imopv mathop) do (
 call emcc.bat %BASE% -c %VL%/%%f.c -o %OBJ%/%%f.o
 if errorlevel 1 exit /b 1
)
call em++.bat %CPP% -I"%EIGEN_DIR%" -c ../third_party/colmap/geometry.cpp -o %OBJ%/geometry.o
if errorlevel 1 exit /b 1
call em++.bat %CPP% -I"%EIGEN_DIR%" -c ../third_party/colmap/epnp.cpp -o %OBJ%/epnp.o
if errorlevel 1 exit /b 1
call em++.bat %CPP% -c ../src/cpu_train.cpp -o %OBJ%/cpu.o
if errorlevel 1 exit /b 1
:link
call em++.bat %CPP% -I"%EIGEN_DIR%" -I"%CERES_SRC%/include" -I"%CERES_BUILD%/include" -I"%CERES_SRC%/internal/ceres/miniglog" engine.cpp "%CERES_BUILD%/lib/libceres.a" %OBJ%/epnp.o %OBJ%/geometry.o %OBJ%/cpu.o %OBJ%/sift.o %OBJ%/generic.o %OBJ%/random.o %OBJ%/host.o %OBJ%/imopv.o %OBJ%/mathop.o -sALLOW_MEMORY_GROWTH=1 -sSTACK_SIZE=4194304 -sMODULARIZE=1 -sEXPORT_NAME=Splatter -sENVIRONMENT=worker -sEXPORTED_RUNTIME_METHODS=HEAPU8,HEAPF32 -o site/splat.js
