# Local validation - v0.9 development

- GCC/MSYS2 C++20: 88/88 core tests (77 existing plus 11 new). The new tests cover signed motor tracking/reversal, per-step torque cap, passive stops and clamped targets, invalid motor config, two-link arm tracking under gravity, physical payload motion, motor reference save/load, legacy v1 scene reader, PID convergence/reset and depth measurement/validation.
- Headless physical robot example finished 600 fixed steps (5 simulated seconds): command shoulder 0.55, elbow -0.8 rad; achieved 0.54838 and -0.80000 rad; tip (1.99243, 2.87224, 0) m, 11 of 96 depth rays hit bodies.
- GTX 1650 live CUDA parity: 240 mixed-body steps plus 360 physical-arm steps with a target change and payload, exact candidate verification, no unexpected fallback; forced overflow recovered on CPU. Arm tip and joint angles matched within 1e-10.
- OpenGL Studio smoke: all ten scenes / 200 frames each on Radeon Vega 8 CPU mode and GTX 1650 CUDA + warm start + four requested workers mode. Editor add/apply/delete/undo/redo and physical scene finite tip / sensor size check passed. CUDA mode: 360 verified provider calls, zero fallbacks.
- Local CMake not installed; branch CI must verify portable SDK configure, build, test, install and external consumer. v0.8 branch CI passed on Windows and Ubuntu. Manual Studio appearance and interaction remain unverified; no robot grasp, calibrated sensors or GPU narrowphase/solver claim.

## Historical v0.8 validation

- GCC/MSYS2: 77/77 tests passed, including all 70 v0.7 regressions and seven new solver tests.
- Warm cache: resting contact, invalidation on body mutation/timestep, restitution, bounded three-box stack, copy determinism and input validation passed.
- Parallel narrowphase: deterministic mixed 400-pair replay across 20 steps, with actual parallel jobs exercised and exact CPU serial/parallel state equality.
- GTX 1650 live CUDA: mixed AABB parity, 240 verified World steps, forced overflow fallback. Studio smoke: 180 frames/all nine scenes in default mode and --warm-start --workers 4 --cuda mode; editor transactions and zero unexpected CUDA fallbacks (320 verified calls).
- Headless SDK example passed. Manual visual acceptance remains outstanding.
- Public repository baseline 8da2600bf6dcad2056804dfa7bc3dfb57f87aeb9 had an incorrect root CMakeLists.txt (example consumer config); correct root SDK configuration restored in development. Previous push CI failed. CMake not installed locally; branch CI must verify configure/build/test/install/consumer.

## Synthetic solver benchmark (local, 1000 pairs / 60 steps / median of 3, milliseconds per step)

| Warm | CPU workers | Median ms/step | Matched cached points | Serial/parallel parity |
|---|---:|---:|---:|---|
| off | 1 | 26.7302 | 0 | PASS |
| off | 4 | 28.1496 | 0 | PASS |
| on | 1 | 30.3509 | 147500 | PASS |
| on | 4 | 26.3255 | 147500 | PASS |

Cold parallel mode was slower on this run; warm-start results were mixed and timings may vary. No general speedup or accuracy claim. Both features remain opt-in.

## Historical v0.7 validation (before GitHub upload)

- Clean versioned GCC 16.2/MSYS2 UCRT64 build, all applications and SDK archives. 70/70 CPU tests passed. SDK example ran (falling ball at y=0.5, IK residual 5.08768e-16 m).
- Live CUDA backend on NVIDIA GTX 1650 via CUDA 13.5/NVRTC: exact candidate equality on three seeded mixed-size sets of 1502 AABBs each (translated origin 0, -1e7, +1e8, including touching boxes). 240 fixed World steps across 30 mixed bodies matched CPU position, velocity, angular velocity and orientation within 1e-10; 240 verified provider calls, no unexpected fallback. Forced 1-pair capacity with 20 overlapping boxes safely returned all CPU pairs. This is correctness evidence, not a speed claim.
- Studio CPU smoke on AMD Radeon Vega 8 GL 4.3 and CUDA-mode smoke on GTX 1650 GL 4.3: each 180 frames, all nine scenes, editor add/apply/delete/undo/redo tested; no GL error. CUDA mode recorded 320 verified calls and zero fallback. No manual visual/file-dialog acceptance performed.
- Face manifold: up to four contact points, symmetric elastic collision and rotated face clipping tests pass, as do three-box stack and ground tests. The tower regression was revised from requiring final displacement >0.5 m to requiring peak displacement >0.25 m, peak block z-speed >1 m/s, projectile final absolute z-speed <1 m/s and finite states throughout. Diagnostic run measured peak displacement about 0.435 m and peak block z-speed 4.207 m/s. A more stable tower may not topple; this tests genuine motion transfer rather than a specific final arrangement. No production stability or energy accuracy claim.
- Legacy demo smoke passed 7 scenes / 210 frames; standalone GPU lab passed CPU parity (max absolute error 0 in the tested workload) and 60 rendered frames. Copied the SDK example to a separate build directory and linked it against the archive using absolute paths; execution passed.
- CMake remains unavailable locally. A clean CMake configure/build/test/install/consumer on Windows and Linux, manual editor acceptance and independent review are release blockers. GPU exact contacts, solver and joint dynamics remain CPU-based. CUDA fallback verification adds CPU work; no live speedup asserted. No GitHub upload or publishing occurred.

## Historical v0.6 results (retained for reference)
# Local validation — v0.6
- GCC 16.2 MSYS2 UCRT64, C++20, -O2, -pthread. Static library and all apps built.
- 63/63 unit and integration tests passed. The 8 new tests cover typed component lifecycle, component validation, stable Scene IDs after body deletion and joint remapping, validated body replacement, scene serialization roundtrip (visuals, bodies, joints, gravity), malformed version rejection, CPU broadphase against brute force, and exact trajectory parity using external CPU provider.
- Linked headless SDK example ran (falling ball settled at y=0.5, IK residual about 5e-16 m).
- Unified Studio: AMD Radeon Vega 8, GL 4.3 core, 180 frames (20 per scene, all 9 scenes). Smoke sent add/apply/delete editor commands and checked entity count and edited position. No GL error at completion. Manual mouse/keyboard, native file dialog, appearance and profiling panel are not manually verified. Save/load stream roundtrip passed in tests, not file-dialog automation.
- NVIDIA GTX 1650, compute capability 7.5, CUDA 13.5 via NVRTC. GPU grid broadphase returned exact sorted CPU candidate arrays for sparse and dense synthetic scenarios; no overflow.
- CMake still unavailable on PATH. verify-cmake.ps1 and CI are configured to run configure/build/test/install and external find_package consumer including CTest, but not executed locally. Previous v0.5 external direct-archive consumer link passed. MIT license added at owner's explicit request. No public publishing occurred.

## CUDA broadphase tests (one run after warmup)
| Boxes | Distribution | Candidate pairs | CPU sweep ms | GPU kernel ms | GPU transfers + host sort ms | Kernel speedup | End-to-end speedup |
|---:|---|---:|---:|---:|---:|---:|---:|
| 20,000 | sparse | 6,734 | 41.05310 | 0.27120 | 1.15550 | 151.38x | 35.53x |
| 3,000 | dense | 58,897 | 13.90500 | 1.74138 | 6.70010 | 7.99x | 2.08x |

Seeded bounded axis-aligned boxes, maximum extent <= 2 meters; GPU grid is specialized to this distribution. CPU sweep validates and sorts complete pairs; GPU interval is grid clearing, binning and traversal; end-to-end includes upload, dispatch, readback and sorting but excludes setup/JIT/allocations and warmup. Single runs are not representative of general performance, GPU uses float input exactly representable in CPU double; no narrowphase, rigid-body integration or rendering measured. CUDA broadphase is an independent benchmark; the World provider API accepts external candidate lists but the live solver still defaults to CPU.

See docs/RELEASE_GATES.md for next acceptance criteria.