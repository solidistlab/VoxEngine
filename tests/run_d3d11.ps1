# Build the hardware test separately so CPU-only CI can still compile it.
param([switch]$BuildOnly)

$ErrorActionPreference = 'Stop'
$source = Split-Path -Parent $PSScriptRoot
$build = Join-Path $source 'build-d3d11'

$previous = $env:CMAKE_BUILD_TYPE
try {
    $env:CMAKE_BUILD_TYPE = 'Release'
    cmake -S $source -B $build -DVOXENGINE_BUILD_TESTS=ON -DVOXENGINE_BUILD_D3D11=ON
    if ($LASTEXITCODE -ne 0) { throw 'D3D11 configure failed' }
} finally {
    $env:CMAKE_BUILD_TYPE = $previous
}
cmake --build $build --target test_d3d11 --config Release --parallel 3
if ($LASTEXITCODE -ne 0) { throw 'D3D11 build failed' }

if (-not $BuildOnly) {
    ctest --test-dir $build -C Release -R '^voxengine_d3d11_motion$' --no-tests=error --verbose
    if ($LASTEXITCODE -ne 0) { throw 'D3D11 hardware regression failed' }
}
