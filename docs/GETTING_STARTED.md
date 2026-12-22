# Build, run and test Aether

## Requirements
- C++20 compiler (locally tested with GCC 16.2, MSYS2 UCRT64), ar for the Windows script, standard threading.
- CMake 3.20+ for CMake workflow. The command-line CPU library needs no graphics or CUDA SDK.
- Modern viewer: Windows, OpenGL 4.3 core driver, MSYS2 UCRT64 GL extension headers.
- CUDA: NVIDIA CUDA-capable GPU, current compatible driver, installed CUDA SDK and NVRTC DLL. CUDA_PATH must point to SDK root. NVRTC dynamically generates PTX; a separate nvcc/MSVC host compile is not required by this path.

## Windows local build
From the root (where build.ps1 lives):
```powershell
g++ --version
ar --version
powershell -ExecutionPolicy Bypass -File .\build.ps1
.\build\v09\aether_tests.exe
.\build\v09\aether_headless.exe
.\build\v09\aether_studio.exe
```
The build creates static library libaether.a and links the apps against it. Close running v0.9 executables before rebuilding. Existing v0.1–v0.4 binaries are retained locally; the source zip excludes compiled binaries, so recipients need to build.

## Portable CMake
```sh
cmake -S . -B build-cmake -DCMAKE_BUILD_TYPE=Release
cmake --build build-cmake --config Release
ctest --test-dir build-cmake -C Release --output-on-failure
```
Use `-DAETHER_BUILD_APPS=OFF -DAETHER_BUILD_TESTS=OFF -DAETHER_BUILD_EXAMPLES=OFF` for a library-only build. The core library and headless tests are intended to be portable; the modern viewer is only configured for MinGW Windows. The legacy viewer also builds on Windows with MSVC. CMake install/export is configured; see validation notes for which workflows have actually run.

## Reproduce benchmarks
```powershell
.\build\v09\aether_benchmark.exe 10000 240
.\build\v09\aether_cpu_benchmark.exe 1000000 120 4 3
.\build\v09\aether_cuda_benchmark.exe 1000000 120
```
Rigid body benchmark arguments: bodies, steps. CPU particles: particle count, steps, worker count (0=auto, max64), repetition count. CUDA: particles, steps. CPU benchmark alternates serial/parallel order across repetitions, reports medians and validates output. CUDA measures event interval and transfers, plus scalar CPU baseline. Use identical particle count and steps when comparing; the rigid-body benchmark is a distinct workload. Run additional repetitions to quantify variance.

## Visual and GPU tests
Close the regular Studio window, then:
```powershell
.\build\v09\aether_studio.exe --smoke
# If NVIDIA CUDA SDK and device are available:
.\build\v09\aether_live_cuda_test.exe
.\build\v09\aether_studio.exe --smoke --cuda
.\build\v09\aether_gpu_lab.exe --smoke
.\build\v09\aether_demo.exe --smoke
```
Studio smoke cycles all ten scenes and editor commands; GPU lab smoke validates particle output against CPU; legacy smoke cycles seven scenes. Hidden smoke windows are expected. Exit code 0 indicates pass.
Manual acceptance: select 1–9, orbit and zoom, pause/step/reset; scene 5 move target, scene 6 choose a reachable goal then a blocked goal, scene 7 apply an impulse to chain, scene 8 adjust count. Observe frame stability and compare numerical stats. Record GPU adapter and driver from console output.

## Troubleshooting
- g++ or ar missing: open MSYS2 UCRT64 shell or add its bin directory to PATH; use proper compiler for your environment.
- linker permission denied: close the running executable, then rebuild. Do not delete unrelated folders.
- modern viewer fails to create context: adapter lacks 4.3 core or driver is unavailable. Use aether_demo.exe for physics/robotics and headless library for tests.
- CUDA executable absent: SDK headers not available in CUDA_PATH when built. CUDA is optional; use CPU benchmark.
- CUDA runtime failing: verify nvidia-smi, CUDA_PATH and compatible NVRTC/driver; report exact status and SDK/driver versions.
- Low particle FPS at 1M: select F1/F2; compute and rendering are different workloads, and an integrated adapter may be selected by Windows.

Run powershell -ExecutionPolicy Bypass -File .\verify-cmake.ps1 after CMake is installed to verify SDK install and external find_package integration. Windows PowerShell can install CMake separately (if you decide to do so) using winget install --id Kitware.CMake --exact; reopen PowerShell afterward. This project does not install software automatically.

Physical robot SDK example: .\build\v09\aether_physical_robot.exe. Studio key 0 selects the physical arm and depth sensor.
