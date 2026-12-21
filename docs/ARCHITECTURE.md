# Architecture and extension points

```text
External C++ application
    -> Aether::aether static SDK
       -> Scene (entity / body binding + snapshots)
          -> World (physics, joints, raycasting, fixed clock)
       -> robotics (arm, drive, grid, navigation)
       -> particles (reference integrator / persistent CPU workers)
    -> consumer's renderer (optional)

Aether Studio (Win32/OpenGL core)
    -> existing seven physics + robotics demos / visual geometry
    -> render_body snapshots -> instanced box and sphere draws
    -> line batch for grid, constraints, LiDAR and route
    -> eighth GPU lab: compute SSBO -> GPU instanced billboards

CUDA benchmark (separate process)
    -> same seeded CPU state
    -> NVRTC + CUDA Driver -> GPU kernel -> readback + parity check
```

The SDK is independent of Windows/GL/CUDA. Scene is a small entity registry; a separate sparse typed Registry provides component queries without a systems scheduler. World owns rigid body and joint arrays; the simulation is CPU-based and sequential. Scene allows entity-bound forces and renderer-neutral snapshots. Studio uses a separate demo controller based on existing demonstrations; it uses the render_body adapter; scene 9 uses a dedicated editable Scene with a native inspector. Existing legacy viewer and standalone GPU viewer remain buildable. Studio uses one modern OpenGL context; instance batches are uploaded per frame, GPU particle state remains resident. The CUDA benchmark is separate, no graphics interoperability.

Extension path:
1. Add a new module under include/aether and src; add translation unit to CMake and build.ps1.
2. Keep public headers platform-independent. Add a reference implementation and analytical/edge-case tests.
3. Export data contracts (plain transforms/snapshots, units and ownership).
4. Add a headless example. Only after that add a visualization.
5. Validate numeric parity before performance tests. Publish repeat counts, hardware and workload details.

Not yet provided: transform hierarchy, asset import, full scene editor, Python/ROS bindings, Vulkan, GPU rigid-body contacts, modern materials, CUDA/GL interop, SLAM or physical robot control. Intended future work: persistent contact manifolds and exact edge-edge contacts, route planner built from sensor maps, parallel narrowphase/solver and profile-backed optimization.

See BROADPHASE.md for the injectable candidate provider and CUDA prototype. See EDITOR.md for the native authoring sandbox.
