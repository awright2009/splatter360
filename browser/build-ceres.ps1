# Run in an activated Emscripten shell with CMake and Ninja in PATH.
param([Parameter(Mandatory)][string]$Source,
      [Parameter(Mandatory)][string]$Eigen,
      [string]$Build="$PSScriptRoot/../build/ceres-web",
      [int]$Jobs=4)
$ErrorActionPreference='Stop'
$Source=(Resolve-Path $Source).Path
$Eigen=(Resolve-Path $Eigen).Path.Replace('\','/')
if(!(Test-Path "$Eigen/Eigen/Core")){throw 'Expected an Eigen 3.4.0 source tree'}
$revision=git -C $Source rev-parse HEAD
if($LASTEXITCODE -or $revision -ne '85331393dc0dff09f6fb9903ab0c4bfa3e134b01'){
    throw 'Use a clean checkout of ceres-solver/ceres-solver tag 2.2.0'
}
$Build=[IO.Path]::GetFullPath($Build)
$config="$Build/eigen-config"
New-Item -ItemType Directory -Force $config |Out-Null
@"
add_library(Eigen3::Eigen INTERFACE IMPORTED)
set_target_properties(Eigen3::Eigen PROPERTIES INTERFACE_INCLUDE_DIRECTORIES "$Eigen")
set(Eigen3_VERSION 3.4.0)
"@|Set-Content "$config/Eigen3Config.cmake" -Encoding ASCII
"set(PACKAGE_VERSION 3.4.0)`nset(PACKAGE_VERSION_COMPATIBLE TRUE)"|Set-Content "$config/Eigen3ConfigVersion.cmake" -Encoding ASCII
emcmake.bat cmake -S $Source -B $Build -G Ninja "-DEigen3_DIR=$config" -DCMAKE_FIND_ROOT_PATH_MODE_PACKAGE=BOTH `
    -DCMAKE_BUILD_TYPE=Release '-DCMAKE_CXX_FLAGS=-msimd128 -DEIGEN_DONT_VECTORIZE -fexceptions' `
    '-DCMAKE_CXX_FLAGS_RELEASE=-O2 -DNDEBUG' -DMINIGLOG=ON -DGFLAGS=OFF -DSUITESPARSE=OFF `
    -DUSE_CUDA=OFF -DLAPACK=OFF -DSCHUR_SPECIALIZATIONS=OFF -DEIGENSPARSE=OFF `
    -DBUILD_TESTING=OFF -DBUILD_EXAMPLES=OFF -DBUILD_BENCHMARKS=OFF
if($LASTEXITCODE){throw 'Ceres configuration failed'}
cmake --build $Build --target ceres -j $Jobs
if($LASTEXITCODE){throw 'Ceres build failed'}
$env:CERES_SRC=$Source
$env:CERES_BUILD=$Build
$env:EIGEN_DIR=$Eigen
Copy-Item "$Source/LICENSE" "$PSScriptRoot/site/Ceres.txt"
Write-Output 'Run .\build.cmd in this same shell to compile the app.'
