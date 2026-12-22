# Aether Engine v0.9 (development)

A C++20 graphics, physics, robotics and GPU-computing framework. This experimental development milestone retains the reusable SDK and all ten Studio environments, with verified live CUDA broadphase, transactional editor history, optional contact warm starting, deterministic parallel CPU narrowphase, torque-limited physics-driven hinges, a two-link physical robot and ideal depth rays.

## Quick start

**Windows (MSYS2 UCRT64 GCC and ar on PATH):**

```powershell
powershell -ExecutionPolicy Bypass -File .\build.ps1
.\build\v09\aether_studio.exe
# Optional NVIDIA live broadphase (CPU-verified):
.\build\v09\aether_studio.exe --cuda
# Experimental solver options (can be combined with --cuda):
.\build\v09\aether_studio.exe --warm-start --workers 4
.\build\v09\aether_solver_benchmark.exe 1000 60 4
```

**Headless CMake build (Linux or Windows):**

```sh
cmake -S . -B build-cmake -DCMAKE_BUILD_TYPE=Release
cmake --build build-cmake --config Release
ctest --test-dir build-cmake -C Release --output-on-failure
```

The C++ library needs only a C++20 toolchain and standard threads. The modern Windows viewer requires OpenGL 4.3 and Khronos extension headers (provided by MSYS2). CUDA benchmark is optional; requires NVIDIA GPU, driver and CUDA SDK containing NVRTC.

## Aether Studio: ten scenes in one window

| Key | Scene |
| --- | --- |
| 1 | Sphere collisions |
| 2 | Tower impact |
| 3 | Domino chain |
| 4 | Inclined ramp |
| 5 | Robot arm inverse kinematics |
| 6 | Autonomous mobile robot, A* and LiDAR |
| 7 | Articulated joint chain and damped spring |
| 8 | GPU particle simulation |
| 9 | Editable scene (add/delete/edit/save/load/undo/redo) |
| 0 | Physical robot + depth camera |

Arrows orbit, wheel zoom, Space pauses, T advances one step when paused, R resets, Esc closes.
Scenes 1–4/7: click body, F impulse, L launch sphere, N spawn spheres, B spawn boxes.
Scene 5: WASD moves arm target in x/z, Q/E height, click target plane.
Scene 6: click ground to designate a goal.
Scene 8: F1/F2/F3 select 10k/100k/1M GPU particles.
Scene 0: A/D set shoulder angle, Q/E set elbow angle; the motor constraints move physical links. Colored rays mark depth hits. R resets. You can also select the tenth scene in the dropdown.

## Use Aether in your own C++ project

```cpp
#include <aether/aether.hpp>
#include <iostream>

int main() {
    aether::Scene scene;
    aether::BodyDesc ball;
    ball.position = {0, 4, 0};
    auto entity = scene.create_body("ball", ball);
    for (int step = 0; step < 120; ++step)
        scene.step(1.0 / 120.0);
    std::cout << scene.transform(entity).position.y << '\n';
}
```

Link against `Aether::aether` using CMake, or `build/v09/libaether.a` with the MSYS2 compiler. See [SDK integration](docs/SDK.md) for both approaches, an installed SDK example, and the public API. All demos and benchmarks are optional for library consumers.

## Documentation

- [Editor guide](docs/EDITOR.md)
- [CUDA broadphase](docs/BROADPHASE.md)
- [Release gates](docs/RELEASE_GATES.md)
- [Getting started and test commands](docs/GETTING_STARTED.md)
- [SDK and integration](docs/SDK.md)
- [Public API reference](docs/API.md)
- [Architecture and extension points](docs/ARCHITECTURE.md)
- [Physics mathematics](docs/RIGID_BODY.md)
- [Robotics mathematics and planning](docs/ROBOTICS.md)
- [GPU computing and benchmarks](docs/GPU.md)
- [Local validation and limitations](docs/VALIDATION.md)
- [Learning exercises](docs/LEARNING.md)
- [Release history](CHANGELOG.md)
- [Contribution workflow](CONTRIBUTING.md)

## Other executables

| Executable | Purpose |
|---|---|
| aether_headless | SDK integration example |
| aether_tests | Unit and integration tests |
| aether_physical_robot | Headless physical arm tracking and depth-ray example |
| aether_solver_benchmark | Serial/parallel narrowphase and warm-start benchmark |
| aether_benchmark | Headless sparse rigid-body CPU benchmark |
| aether_cpu_benchmark | Serial versus persistent-worker particle benchmark |
| aether_cuda_benchmark | CUDA particle benchmark and CPU parity (optional) |
| aether_live_cuda_test | Live CUDA candidate and trajectory parity, overflow fallback |
| aether_cuda_broadphase | CUDA uniform-grid candidate generation experiment |
| aether_demo | Legacy v0.3 viewer, retained |
| aether_gpu_lab | Standalone v0.4 GPU lab, retained |

Builds are written to a versioned directory so older local executables are not overwritten. The project is an educational experimental SDK, not a production or real-world robot safety system. Licensed under MIT (see LICENSE). The public repository contains development source; a stable production release has not been declared.

## Development status
The v0.9 branch is experimental. Read [physical robotics](docs/PHYSICAL_ROBOTICS.md) for joint drives, example and sensor semantics. Read [solver options](docs/SOLVER.md) and [validation](docs/VALIDATION.md) before enabling them. CPU serial cold starting is the default; the GPU still supplies broadphase candidates only. No universal speedup is claimed.
