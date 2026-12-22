# Release gates: close limitations with evidence

| Gap identified in 0.5 | v0.6 result | Required next gate |
|---|---|---|
| Viewer only | Editable scene, actual add/delete/property changes, scene save/load, inspector and profiling sidebar | Manual UX acceptance, transform gizmos, hierarchy, undo/redo, assets and generic editing across all scenes |
| GPU spatial partition | Real CUDA grid, full candidate-set parity for synthetic sparse/dense boxes; World provider hook | Implement live CUDA provider with arbitrary bounds/domain, robust capacity and CPU fallback; test full trajectories |
| GPU collision resolution | Still CPU-based, explicit boundary | Parallel narrowphase, deterministic contact islands, stability/energy tests, fallback |
| Entity registry | Stable Scene IDs across removal; independent generic typed Registry with add/remove/query/destroy | Integrate ECS components/systems with Scene, hierarchy, serialization schema, performance tests |
| Build portability | Static external link tested previously; CMake verification script plus CI consumer run | Run clean CMake configure/build/test/install and external consumer on Windows/Linux; no claims until green |
| Public reuse | MIT LICENSE selected by owner | Publish repository/source archive when owner requests; include license, reproducible examples and clean CI |

A release passes only when feature-specific tests pass, existing tests remain green, exact benchmark workload and measurements are recorded, and manual visual tests are performed for UI changes. Unverified capabilities stay marked as such. Never equate candidate generation with exact contacts, particle throughput with rendered FPS, or a sparse ECS prototype with a production ECS.

## v0.7 gate updates
- Live CUDA provider: require complete mixed-domain candidate parity, full trajectory parity and forced overflow fallback; CPU remains default until representative performance is measured.
- Editor history: require transaction/redo/capacity tests and automated integration; manual usability and file-dialog checks remain.
- Box contacts: preserve existing collision, stack and impact regression tests; add manifold-specific validation before release.
- Public release remains blocked until cross-platform clean CMake build/install/consumer validation, manual Studio acceptance, documentation review and independent contributor testing. Do not present the solver as production-grade or a real-world robotics safety system.

### Verified locally
70 CPU tests; mixed-domain GPU parity, 240-step trajectory match and forced overflow fallback; 180-frame CPU and CUDA Studio smoke each. No manual appearance/file dialog acceptance or cross-platform CMake result. These were the local v0.7 results prior to the subsequent public repository upload.

## v0.8 development gates
Local core and CUDA checks passed; parallel narrowphase and warm starting are optional. Open a draft PR, require Windows/Linux CMake SDK CI before merging, and do not tag a production release. Persistent geometry, contact islands, GPU solve, manual editor acceptance and representative stability/performance validation remain open.

## v0.9 gates
Motor tracking, per-step torque, passive limits, payload contact, PID, depth sensor, scene compatibility, CPU/CUDA Studio smoke and installed SDK cross-platform CI required. No claim of gripper/pick-and-place or physical robot safety. Keep draft PR stacked on v0.8 until owner reviews and merges.
