# Integrate Aether into your project

## Public headers and library
The static library exports C++20 classes; include <aether/aether.hpp> or the individual world, scene, robotics, particles and parallel_particles headers. The SDK has no dependency on an OpenGL window or CUDA. The CPU SDK has no CUDA dependency. The optional Windows CUDA backend has its own static archive and API (see BROADPHASE.md); the renderer is not exported as an SDK.

### Option A: CMake source subdirectory
Place the Aether source folder beside your project:
```cmake
cmake_minimum_required(VERSION 3.20)
project(MySimulation LANGUAGES CXX)
set(AETHER_BUILD_APPS OFF CACHE BOOL "")
set(AETHER_BUILD_TESTS OFF CACHE BOOL "")
set(AETHER_BUILD_EXAMPLES OFF CACHE BOOL "")
add_subdirectory(AetherEngine)
add_executable(my_app main.cpp)
target_link_libraries(my_app PRIVATE Aether::aether)
```
The public target supplies include paths, C++20 and standard threads.

### Option B: installed SDK
From AetherEngine:
```sh
cmake -S . -B sdk-build -DAETHER_BUILD_APPS=OFF -DAETHER_BUILD_TESTS=OFF -DAETHER_BUILD_EXAMPLES=OFF
cmake --build sdk-build --config Release
cmake --install sdk-build --config Release --prefix sdk-install
cmake -S examples/consumer -B consumer-build -DCMAKE_PREFIX_PATH=sdk-install
cmake --build consumer-build --config Release
```
Consumer uses find_package(Aether CONFIG REQUIRED) and target_link_libraries(my_simulation PRIVATE Aether::aether). Use absolute SDK install path if relative prefix resolution differs by shell or generator. Use a compatible compiler, architecture and configuration. CMake installation has been configured but check the validation report for local testing status.

### Option C: directly link static archive (tested MSYS2)
Run build.ps1, then from AetherEngine:
```powershell
g++ -std=c++20 -pthread -Iinclude examples/headless.cpp build/v07/libaether.a -o my_simulation.exe
.\my_simulation.exe
```
For an external folder, point -I to absolute AetherEngine/include and pass the absolute path to libaether.a. Link the library *after* your translation units. Don't mix incompatible compiler ABIs.

## Your first simulation
The example below creates an anchor, a moving body and a spring. It returns visual transforms independently of rendering:
```cpp
#include <aether/aether.hpp>
#include <iostream>
int main() {
    aether::Scene scene;
    aether::BodyDesc anchor, ball;
    anchor.mass = 0;
    anchor.position = {0, 5, 0};
    ball.position = {2, 3, 0};
    auto a = scene.create_body("anchor", anchor);
    auto b = scene.create_body("ball", ball);
    aether::JointDesc spring;
    spring.kind = aether::JointKind::spring;
    spring.rest_length = 2;
    scene.create_joint(a, b, spring);
    for(int i=0;i<600;++i) scene.step(1.0/120.0);
    for(const auto& item : scene.snapshot())
        std::cout << item.entity << ": " << item.transform.position.y << '\n';
}
```
Snapshot owns its vector of plain render records; pass these into your own graphics renderer or export positions to a simulator. Physics properties are authoritative for physical entities, and visual-only entities may be moved freely. Per-entity deletion via destroy is supported; no transform hierarchy yet. Scene save/load is documented in EDITOR.md. IDs are scene-local and not recycled during forward editing of a Scene instance; undo/redo restores prior snapshots, so reacquire references and selection after restore. A Scene is not a concurrent data structure.

## Robot building blocks
```cpp
aether::robotics::Arm arm({0,1.3,0}, 2.6, 2.2);
auto ik = arm.inverse({2,3,1});
auto tip = arm.forward(ik.angles).tip;
```
For navigation, create a known obstacle World, initialize a Grid, call add_obstacles, initialize Navigator::drive.pose, set_goal, then update at fixed steps. DifferentialDrive::scan returns range samples from world geometry; it does not automatically update the occupancy grid.

## Particle workloads
```cpp
auto particles = aether::make_particles(100000, 42);
aether::ParticleExecutor pool(4);
for(int i=0;i<120;++i) pool.step(particles, 1.f/120);
```
Do not reallocate/mutate the vector during a blocking parallel step; worker pool owns threads, not particles. The CUDA particle and broadphase benchmarks are separate executables. For custom GPU work refer to apps/cuda_benchmark.cpp and docs/GPU.md.
