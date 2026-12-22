# 0.9.0 development

- Torque-limited hinge position motors and unilateral angular limits, signed angular position/speed.
- Physics-driven planar robot arm and ideal depth camera sample, scalar PID controller.
- Tenth Studio scene plus headless physical robot example.
- Scene version 2 motor serialization with v1 reader compatibility.
- Eleven additional robotics and contact tests.

# 0.8.0 development

- Optional persistent contact impulses with bounded matching, invalidation and warm start.
- Optional deterministic CPU parallel narrowphase; serial solve remains unchanged in design.
- Solver benchmark, seven additional tests, Studio flags and telemetry.
- Restore correct root CMake SDK configuration for GitHub CI.

# v0.7.0 (experimental)

- Optional live CUDA broadphase with adaptive domain, reusable buffers and verified CPU fallback.
- Bounded transactional scene authoring history, Undo and Redo controls.
- Clipped face contact manifolds (up to four points) for box pairs, with a single-point edge fallback.
- Added SDK and integration regression cases.
- All previous environments retained; CPU backend remains default.

# Release history

## 0.6.0
- MIT license chosen by project owner.
- Editable scene 9, native inspector and profiler, add/delete, save/load.
- Scene entity deletion and rigid-body replacement, generic typed component registry.
- CPU candidate reference, broadphase provider hook, real CUDA grid benchmark.
- CMake installed consumer verification script and CI acceptance.

## 0.5.0
- Scene entity registry, body binding, render snapshots, umbrella header, static SDK, CMake export/install and standalone consumer example.
- Unified OpenGL 4.3 core Studio: 7 prior scenes + GPU Lab.
- Persistent parallel CPU particle executor, median-based comparison benchmark and tests.
- Documentation, integration instructions, troubleshooting, contributing workflow.
- Prior legacy viewers and CUDA benchmark retained.

## 0.4.0
- Real CUDA NVRTC particle workload with CPU parity and performance measurement.
- OpenGL core compute shader particle viewer and instanced rendering.

## 0.3.0
- Distance, ball, hinge and spring constraints; robot arm, differential drive, LiDAR, A* known-map navigation.

## 0.2.0
- Oriented boxes, SAT collisions, quaternions, angular dynamics, friction, raycasting and interactive scenes.

## 0.1.0
- Sphere physics, fixed-step clock, CPU benchmark, initial OpenGL viewer.
