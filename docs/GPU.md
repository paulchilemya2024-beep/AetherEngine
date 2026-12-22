# GPU engineering notebook — v0.4
## CPU versus GPU
The particle data layout is two adjacent aligned vec4 records (32 bytes): position and velocity, both with one auxiliary value. Each particle is integrated independently using a fixed 1/120 s timestep, damping and reflecting box boundaries. This workload is parallel and memory-bandwidth sensitive. It is intentionally simpler than rigid-body contact solving: contacts depend on multiple neighbors and synchronization.

## CUDA
The CUDA Driver API loads NVRTC-generated PTX into the current primary context. The kernel launches ceil(n/256) blocks of 256 threads. Each thread checks its global particle index before updating. State stays on-device for all timed steps. CUDA events measure the stream interval; a separate host clock includes H2D and D2H. The CPU and GPU start from identical seeded state; verify all eight float components after the run, with finite checks.

Run:
```powershell
.\build\v09\aether_cuda_benchmark.exe 10000 120
.\build\v09\aether_cuda_benchmark.exe 100000 120
.\build\v09\aether_cuda_benchmark.exe 1000000 120
```
Repeat each test multiple times for a reliable benchmark and record medians. Kernel timing may include device idle intervals between dispatches, while transfer-inclusive numbers are the better end-to-end comparison for one upload and one download. Compare against a multithreaded CPU baseline before making broader claims.

## OpenGL Core
OpenGL 4.3 compute shaders update the SSBO. The vertex shader indexes the same storage buffer through gl_InstanceID; gl_VertexID selects six billboard vertices. The shader storage barrier makes writes visible to subsequent compute and graphics reads. This is GPU-resident simulation and rendering on the selected OpenGL adapter. Additive blending renders particles as glowing disks. The shader path is separate from CUDA; no interop is implemented.

## Experiments
1. Try 64, 128 and 256 CUDA threads per block; adjust launch and rerun numerical tests and timings.
2. Compare 32-byte array of structures against a structure-of-arrays layout. Measure coalescing and effective memory bandwidth; do not assume the result.
3. Profile transfers versus kernels for 1, 10 and 120 simulation steps per upload.
4. Replace the nominal independent field with a particle interaction using a tiled shared-memory kernel. Start small, validate against CPU and benchmark.

## v0.6 addition
The persistent CPU worker pool uses exclusive index ranges; a blocking synchronization point finishes all partitions before returning. The CPU benchmark alternates serial and parallel execution order across repeats and reports the median and max component error. Studio unifies the physics and robotics demos with the modern GPU lab; CUDA remains a separate runner.

## v0.7 live rigid-body broadphase
See BROADPHASE.md. The optional CUDA backend is live; verified mode runs the CPU reference sweep too. All actual contact resolution stays on CPU.
