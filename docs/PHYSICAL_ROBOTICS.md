# Physical robotics in v0.9

This milestone is distinct from the earlier geometric Arm inverse-kinematics demo. The two-link planar robot consists of three bodies connected by physical hinges, allowing gravity and other collision bodies to influence motion. The motor applies angular impulses, not direct transform changes. The tenth Studio scene is key 0.

## Build and run

```powershell
.\build\v09\aether_physical_robot.exe
.\build\v09\aether_studio.exe --cuda --warm-start --workers 4
```

Select scene 0 (or Physical Robot + Depth Camera). A/D changes shoulder angle; Q/E changes elbow angle. The title shows measured versus commanded radians. Both targets are clamped to configured angular limits. The cyan sample rays and hit points show a fixed ideal depth sensor. The platform and loose block are collision bodies; the robot may interact with them. The visual tip marker is not a gripper.

## SDK example

```cpp
#include <aether/aether.hpp>
aether::World world;
auto arm = aether::robotics::ArticulatedArm::create(world);
arm.target(world, .55, -.8);
for (int i=0; i<600; ++i) world.step(1.0/120);
auto tip = arm.tip(world);
auto rays = aether::robotics::depth_scan(
    world, {.5,4,3}, {1,-.5,-3}, {0,1,0}, 12,8,.7,7);
```

World owns all bodies/joints. ArticulatedArm stores their indices; recreate after World::clear or topology erasure (indices may be remapped). Use the returned joint IDs for World::hinge_angle and World::hinge_speed.

## Hinge drive algorithm

JointDesc::drive contains motor enable, limit enable, target radians, position gain (1/s), max speed (rad/s), max torque (N m), lower/upper angles and local reference axes. At creation, default zero references establish angle zero from current orientation. Explicit perpendicular references allow reconstruction (scene snapshots preserve them). Relative angle uses projected references and atan2 around the world hinge axis; it is a signed principal angle, not a multirevolution encoder. Limits must lie strictly inside (-pi,pi). A command outside enabled limits is clamped.

A position servo sets desired angular speed to clamp(gain * error, +/- max_speed). Each constraint iteration computes the relative speed error divided by effective angular inverse inertia. The accumulated per-step motor impulse is clamped to +/- max_torque * dt. Equal/opposite angular impulses are applied. The two unilateral stop impulses oppose predicted crossing and gently recover penetration. Limits are iterative velocity constraints, not exact hard geometric limits; very large forces, spikes or coarse timesteps can violate them. Use 120 Hz fixed step for the sample. Motor and stop impulses are separate, so a stop reaction is not bounded by motor torque.

## PID
PidController is a reusable scalar controller with derivative on measurement, bounded integral/output and conditional integration when saturation would increase windup. It is separate from the built-in hinge velocity servo. No derivative filter or dynamics identification is provided.

## Depth sensor

depth_scan returns row-major pinhole rays using vertical FOV radians, width/height aspect and Euclidean ray distance in meters. Every sample includes hit flag, optional closest body ID, end point and distance. A miss returns max_range and its endpoint. Maximum resolution is 512 x 512. It samples the same World raycast used by LiDAR, supporting spheres and oriented boxes. It does not sense the implicit ground plane (create a static ground body if needed), model camera intrinsics beyond FOV, produce RGB, simulate noise, distortion, latency or GPU ray tracing.

## Scene compatibility

Scene save writes AETHER_SCENE 2 with motor/limit parameters and reference axes. Reader accepts version 1 (no drives) and version 2. Version 1 readers cannot load v2 files. Runtime controller state and solver caches remain unsaved.

## Scope and limitations

Not a production robot dynamics engine. No prismatic/multiaxis joints, powered grippers, force-controlled grasping, URDF, ROS, joint feedback torque telemetry, calibrated sensor models or sim-to-real guarantees yet. The collision solver remains CPU-based; CUDA is verified broadphase only. This milestone demonstrates controlled rigid-body manipulation by contact, not a validated pick-and-place task.
