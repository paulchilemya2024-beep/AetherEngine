$ErrorActionPreference = 'Stop'
Push-Location $PSScriptRoot
try {
    $compiler = (Get-Command g++ -ErrorAction Stop).Source
    $archiver = (Get-Command ar -ErrorAction Stop).Source
    New-Item -ItemType Directory -Force build/v09/obj | Out-Null
    $flags = @('-std=c++20','-O2','-Wall','-Wextra','-Wpedantic','-pthread','-Iinclude')
    $objects = @()
    foreach ($name in @('world','robotics','particles','scene','parallel_particles','broadphase','safe_broadphase')) {
        $object = "build/v09/obj/$name.o"
        & $compiler @flags -c "src/$name.cpp" -o $object
        if ($LASTEXITCODE -ne 0) { throw "Compile failed: $name" }
        $objects += $object
    }
    & $archiver rcs build/v09/libaether.a @objects
    if ($LASTEXITCODE -ne 0) { throw 'Static library creation failed' }
    function Build-App($source,$name,[string[]]$extra=@()) {
        & $compiler @flags $source build/v09/libaether.a @extra -o "build/v09/$name.exe"
        if ($LASTEXITCODE -ne 0) { throw "Build failed: $name (close a running v0.9 executable before rebuilding)" }
    }
    Build-App 'tests/tests.cpp' 'aether_tests'
    Build-App 'examples/headless.cpp' 'aether_headless'
    Build-App 'examples/physical_robot.cpp' 'aether_physical_robot'
    Build-App 'apps/benchmark.cpp' 'aether_benchmark'
    Build-App 'apps/solver_benchmark.cpp' 'aether_solver_benchmark'
    Build-App 'apps/cpu_benchmark.cpp' 'aether_cpu_benchmark'
    $gl = @('-lopengl32','-lgdi32','-luser32','-lcomdlg32')
    Build-App 'apps/demo_win32.cpp' 'aether_demo' $gl
    Build-App 'apps/gpu_lab_win32.cpp' 'aether_gpu_lab' $gl
    if ($env:CUDA_PATH -and (Test-Path (Join-Path $env:CUDA_PATH 'include/cuda.h'))) {
        & $compiler @flags "-I$env:CUDA_PATH/include" -c src/cuda_broadphase.cpp -o build/v09/obj/cuda_broadphase.o
        if ($LASTEXITCODE -ne 0) { throw 'CUDA backend compile failed' }
        & $archiver rcs build/v09/libaether_cuda.a build/v09/obj/cuda_broadphase.o
        if ($LASTEXITCODE -ne 0) { throw 'CUDA archive failed' }
        & $compiler @flags -DAETHER_WITH_CUDA apps/studio_win32.cpp build/v09/libaether_cuda.a build/v09/libaether.a @gl -o build/v09/aether_studio.exe
        if ($LASTEXITCODE -ne 0) { throw 'CUDA studio failed' }
        & $compiler @flags apps/live_cuda_test.cpp build/v09/libaether_cuda.a build/v09/libaether.a -o build/v09/aether_live_cuda_test.exe
        if ($LASTEXITCODE -ne 0) { throw 'CUDA test build failed' }
        Build-App 'apps/cuda_benchmark.cpp' 'aether_cuda_benchmark' @("-I$env:CUDA_PATH\include")
        Build-App 'apps/cuda_broadphase.cpp' 'aether_cuda_broadphase' @("-I$env:CUDA_PATH\include")
    } else { Build-App 'apps/studio_win32.cpp' 'aether_studio' $gl; Write-Warning 'CUDA SDK not detected; CUDA backend skipped' }
    & .\build\v09\aether_tests.exe
    if ($LASTEXITCODE -ne 0) { throw 'Tests failed' }
    & .\build\v09\aether_headless.exe
    if ($LASTEXITCODE -ne 0) { throw 'SDK example failed' }
    & .\build\v09\aether_physical_robot.exe
    if ($LASTEXITCODE -ne 0) { throw 'Physical robot example failed' }
    Write-Host 'Build complete. Run .\build\v09\aether_studio.exe'
} finally { Pop-Location }
