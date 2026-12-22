# CUDA broadphase experiment and integration boundary
The broadphase rejects obviously disjoint pairs before expensive exact collision detection. v0.6 adds a generic CPU sweep reference and a CUDA uniform-grid benchmark.

## GPU benchmark
```powershell
.\build\v09\aether_cuda_broadphase.exe 20000
.\build\v09\aether_cuda_broadphase.exe 3000 dense
```
Inputs are synthetic seeded axis-aligned float boxes in a bounded domain [-32,32] with widths <= 2. The GPU uses 32^3 cells with side length 2. Put each box in the cell of its center using a linked head/next structure (atomic exchange). Because two boxes can overlap only if their centers differ by at most one cell width per axis, inspect the 27 neighboring cells. Compare bounds exactly, emit pair only if j>i. Atomic counter and capped output buffer detect overflow; overflow fails, never returns a truncated success. GPU result is sorted on host and compared element-for-element with a double-precision CPU sweep over exactly representable input values. Input count is limited to 100k sparse or 5k dense.

## Plugin contract
```cpp
aether::World world;
world.set_broadphase(aether::sweep_candidates);
// or on a Scene:
aether::Scene scene;
scene.set_broadphase(aether::sweep_candidates);
```
Default remains built-in CPU sweep. A provider receives current bounds after integration, before narrowphase. Return every overlapping pair with valid body indices, including touching AABBs. Extra nonoverlapping pairs are filtered; duplicates are normalized/deduplicated. World filters noncolliding static/joint pairs and orders contacts in baseline sweep order. A custom provider is trusted for completeness; missing candidates can cause missed collisions. Provider exceptions occur mid-step; do not assume rollback. Empty provider restores default. This enables future CUDA-backed providers without changing narrowphase, contacts or constraints. The fixed-domain benchmark remains a separate historical experiment.

## Live CUDA provider (v0.7)
In Studio use `aether_studio.exe --cuda`. CPU remains default. For SDK consumers link the optional `libaether_cuda.a` before `libaether.a`, or enable `-DAETHER_BUILD_CUDA=ON` and link `Aether::cuda`.

```cpp
#include <aether/aether.hpp>
#include <aether/cuda_broadphase.hpp>
#include <memory>
auto gpu = std::make_shared<aether::CudaBroadphase>();
auto safe = std::make_shared<aether::SafeBroadphase>(
    [gpu](const auto& bounds){ return gpu->candidates(bounds); });
aether::World world;
world.set_broadphase([safe](const auto& bounds){return (*safe)(bounds);});
```

The backend uses double-precision AABB comparisons. Host bins centers into a dynamic 32-cubed domain; cell width exceeds the largest box extent and spans center ranges. Overlapping centers therefore differ by no more than one cell in each axis. A persistent device grid and reusable buffers generate all pairs in the 27 neighboring cells. Capacity and numeric limits are checked; errors or overflow discard the GPU result. SafeBroadphase canonicalizes and compares complete results against CPU sweep by default. On mismatch, invalid IDs, exceptions, or missing provider it returns the CPU result; the report exposes counts and last failure. Initialization errors must be caught separately by callers (Studio does so). Single-threaded provider use only. The optional verify=false mode trusts completeness and is not release-certified; fallback still handles explicit errors. No GPU speedup is claimed for verified live mode since it also performs the CPU sweep, transfers and sorting. GPU narrowphase, solver and joint integration remain future work.
