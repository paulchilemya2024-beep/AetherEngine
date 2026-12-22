# Aether public API reference (v0.7)

All types are in namespace aether except robotics types in aether::robotics. Units are meters, seconds, kilograms and radians; colors are RGB in [0,1]. Position is right-handed y-up. Headers contain complete declarations and defaults.

| Module / header | Types and operations |
|---|---|
| math.hpp | Vec3 arithmetic, dot/cross, length, unit, abs, hadamard; Quat rotation, conjugate, normalize, axis_angle; Aabb |
| world.hpp | BodyDesc, Body, BodyId, Shape, Stats, RayHit, JointKind, JointDesc, World, FixedClock |
| scene.hpp | Scene, EntityId, Transform, Entity, RenderItem, render_body |
| robotics.hpp | Arm, ArmAngles, ArmPose, IkResult, DifferentialDrive, DrivePose, ScanRay, Grid, Cell, Navigator |
| particles.hpp | Particle, make_particles, step_particles, particle_max_error |
| parallel_particles.hpp | ParticleExecutor |
| aether.hpp | umbrella include + version string |

### World
- World(gravity={0,-9.81,0}, ground=true): the implicit ground is y=0.
- create(BodyDesc): returns index-like BodyId; mass=0 static, positive mass dynamic, radius/half-extents must be positive, orientation normalized. Shape is sphere or oriented box.
- body(id), bodies(): read-only references, invalid IDs throw; references may be invalidated by creation/clear. Do not retain across modifications.
- add_force, add_torque: accumulate for one simulation step; force in N, torque in N·m.
- apply_impulse(id, impulse, world_point): immediately changes linear/angular velocity in kg·m/s.
- create_joint(JointDesc): local anchor/axis points; distance, ball, hinge or spring, optionally enable collisions between linked bodies. Returns joint index.
- anchor(id, local), joint_error(index), joints(): inspect constraint geometry; for ball/hinge error is anchor separation (not angular error).
- step(dt): dt must be >0 and <=0.1 s; recommend 1/120. Sequential impulse contacts and constraints.
- raycast(origin,direction,max_distance): nearest positive body surface intersection or nullopt. Normalizes direction; implicit ground not included.
- stats(): broadphase candidates, narrowphase pair contacts, ground contacts for latest step.
- clear(): invalidates all BodyIds/joint indices; IDs reused by World, unlike Scene IDs.

### Scene
- create_visual(name,shape,Transform,color): create visual entity without collision/physics. Transform.scale is sphere radius (uniform) or box half extents.
- create_body(name,BodyDesc,color): creates entity and attached body.
- entity(id): const record; transform(id): current world-space transform.
- set_transform(id,t) only visual entities; replace_body(id,desc) deliberately replaces physics state or use force/torque/impulse and step. set_color works for both.
- create_joint(entityA,entityB,JointDesc): binds actual body IDs internally; supplied a/b fields ignored.
- add_force, add_torque, apply_impulse: require a physical entity.
- snapshot(): owns vector of RenderItem in entity insertion order, independent of rendering. No automatic mesh assets; primitives only.
- physics(): const underlying World for raycast, stats, and body/constraint queries.
- step(dt), clear(): clear invalidates entities, subsequent IDs monotonic within instance. Entity deletion and versioned text serialization are available; no hierarchy, asset loading or scripting. The separate generic Registry provides typed component queries.
- invalid arguments throw std::invalid_argument; missing IDs throw std::out_of_range. Names are labels, not unique keys.

### FixedClock
Construct timestep and max steps per frame. advance(frameSeconds, callback) invokes callback on fixed simulation steps, returns count. alpha gives remainder fraction, dropped_seconds tracks discarded backlog. reset clears clock. Caller chooses visual interpolation; not yet automatic.

### Robotics
- Arm(base, first, second): two links plus base yaw; forward(angles) gives base/elbow/tip. inverse(target) gives angles and reachability, projects infeasible targets; track(target,dt,max_rate) changes angles subject to rate cap. No collision/joint-limit model.
- DifferentialDrive: public pose / wheel_base; step(left,right,dt) using linear wheel m/s; scan(world,count=72,range=6,height=.65) returns full 360-degree range samples.
- Grid(w,d,resolution,origin): locate(world), center(cell), free(cell), block(cell), add_obstacles(world,inflation), plan(start,goal). A* four-connected moves, conservative occupancy from AABBs, empty vector when no path.
- Navigator: public drive; set_goal(grid,goal), update(grid,dt), path, waypoint, arrived, blocked. Goal snapped to cell center; known static grid and simple waypoint following, not sensor-based mapping.

### Particles and threading
- Particle: 32 bytes, 16-byte aligned, positions and velocities + auxiliary pad/temperature.
- make_particles(count,seed=42): 1..4M seeded initial state; repeatability within same standard library implementation.
- step_particles(vector,dt): independent bounded force field, not collision dynamics.
- particle_max_error(a,b): maximum component absolute difference; infinity for nonfinite, throws size mismatch.
- ParticleExecutor(workers=0): persistent worker threads, auto hardware count capped at 32 or explicit max64. step blocks until all workers complete; independent partition, CPU reference parity. Executor noncopyable; do not destroy during step or modify vector concurrently. No job scheduler for arbitrary tasks.

### v0.6 authoring and component additions
- Scene::rename, destroy, replace_body, entity_from_body, save(stream), static load(stream). World::erase swaps the final body ID into the removed index, remaps surviving joints, removes incident joints; Scene repairs the stable entity mapping. World::describe and replace inspect and replace physical state. Scene::set_broadphase / World::set_broadphase accept a callable on AABBs; see BROADPHASE.md for mandatory completeness contract.
- Registry: create, alive, size, destroy, emplace<T>(id,args), has<T>, get<T>, remove<T>, view<Components...>() returning matching stable IDs in order. IDs are local; no system scheduler or archetype storage. Do not retain component references after removal/destruction. Independent of Scene's internal records.
- Scene::save/load use a versioned text document, not full deterministic replay. No implicit process I/O.

## v0.7 additions
- SafeBroadphase: callable provider verifier with CPU fallback; report() exposes accelerated, verified and fallbacks counters and last_error.
- CudaBroadphase: optional Windows NVIDIA implementation; see BROADPHASE.md for linking and lifetime.
- SceneHistory: commit(current, next), undo(current), redo(current), clear(), bounded counts. Undo/redo restores a complete Scene snapshot, not a simulation frame.
- Stats::manifold_points: number of body-body contact points; contacts continues to count touching body pairs only. Ground point count is separate.

## v0.8 development
SolverOptions, World::set_solver_options, World::solver_options, Scene::set_solver_options. Stats::warm_started and Stats::narrowphase_workers. See SOLVER.md for matching and thread behavior.

## v0.9 development
HingeDrive, JointDesc::drive, World::hinge_angle, World::hinge_speed, World::set_hinge_target and Scene::set_hinge_target. robotics::ArticulatedArm, PidController and depth_scan. See PHYSICAL_ROBOTICS.md for units, example and limitations.
