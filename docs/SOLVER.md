# v0.8 solver experiments

## How to enable
```cpp
aether::World world;
world.set_solver_options({true, 4}); // warm start, up to four CPU narrowphase workers
```
Scene forwards the same options. Studio: `aether_studio.exe --warm-start --workers 4 [--cuda]`. Flags are independent; defaults preserve the cold serial solver. Worker count 1–32; fewer jobs are used for small workloads. The settings and cache are runtime-only and not serialized to scene files; World value copies (including undo history) copy the cache.

## Persistent impulse history
Contact geometry is still regenerated every step. An ordered body-pair key and matching local anchors identify nearby points across consecutive fixed steps, with a normal-alignment threshold, one-to-one matching and bounded friction. A matched, non-impact impulse is damped by 0.85 and applied before iterative solving. The impulses remain an initial guess, not a substitute for solving. A new timestep, replacement, erasure, creation of a joint, clear, disabling warm start or a missing contact invalidates the relevant history (global invalidation for mutation). Restitution contacts do not use the cache. Body-pair order changes can discard valid history instead of matching incorrectly. This is persistent impulse history, not persistent geometry or feature-ID manifolds.

## Parallel collision stage
Sweep/CUDA verification and joint filtering are serial. Eligible pairs are divided into contiguous chunks of roughly 128 or more pairs, checked using independent tasks which only read body transforms. The main thread merges results in original sweep order before applying impulses, so the iterative solver remains serial and deterministic on the tested machine. Threads are launched per step; there is no persistent pool, contact islands or GPU narrowphase. Smaller workloads may be slower.

`Stats::warm_started` counts matched contact points; `Stats::narrowphase_workers` reports actual jobs (0 if no eligible pairs, 1 serial). These appear in the Studio profiler.

## Reproduce
```powershell
.\build\v09\aether_tests.exe
.\build\v09\aether_solver_benchmark.exe 1000 60 4
.\build\v09\aether_studio.exe --smoke --warm-start --workers 4 --cuda
```
The benchmark builds 1000 independent mixed sphere/box contacts over static boxes, 60 fixed steps, three repetitions per configuration; serial/parallel run order alternates. It compares all final positions, velocities, angular velocities and orientations exactly for equivalent warm settings. Reports median end-to-end step time; this is a local synthetic workload, not a production performance claim. Warm and cold trajectories can differ by design.

## Next steps
Persistent worker pool, stable contact feature IDs, larger diverse stack and energy studies, continuous collision detection, graph-based contact islands and eventually GPU narrowphase/solver. Keep these experimental modes opt-in until broader validation and performance evidence exist.
