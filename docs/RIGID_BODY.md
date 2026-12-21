# v0.2 engineering notebook — angular dynamics and contact geometry

## Rotation and inertia
A quaternion encodes the orientation of a body without Euler-angle gimbal lock. The world-space rotation of vector v is q v q* (implemented using cross products). If the angular velocity vector is world-space omega, the orientation update is q_next = delta_q * q, where delta_q is the axis-angle rotation with axis omega / |omega| and angle |omega| dt.

For a solid sphere, I = (2/5) m r^2. For a box with half-extents (hx, hy, hz), Ixx = m (hy^2 + hz^2)/3, with analogous formulas for Iyy and Izz. The inertia tensor is diagonal only in principal body coordinates; inverse inertia applied in world coordinates is R I_body^-1 R^T.

Angular acceleration = I_world^-1 (torque - omega cross (I_world omega)). Angular integration is explicit first order and should be improved before highly dynamic simulations.

## Collision pipeline
1. Compute AABBs of rotated shapes.
2. Sort minimum x coordinates and scan until overlap is impossible.
3. Reject separated y/z intervals.
4. Test the true geometry: sphere distance, closest point on box, or SAT for two oriented boxes.
5. For SAT test three face axes from each box and nine cross-products of edge axes; if any axis separates the projections, there is no contact.
6. Build contacts (up to four clipped points for box face contacts; single approximate point for edge-edge/degenerate cases; penetrating vertices on the ground).
7. Solve accumulated normal and tangential impulses over 12 iterations (48 when a pair has a multi-point manifold).
8. Correct remaining positional penetration.

The effective inverse mass along a collision normal includes both inverse mass and angular terms. The friction impulse is clamped to a disk of radius mu times the accumulated normal impulse. v0.7 clips the incident face to the reference face side planes, retains penetrating points (at most four), and applies translational positional correction once per pair. Contact points are rebuilt each step; persistent manifolds, accurate edge-edge contacts, warm starting and better positional correction are still needed.

## Rays as sensors
Ray = origin + direction * t. Use the sphere quadratic or transform to box-local coordinates and intersect slabs. The returned t is meters because input direction is normalized. The nearest positive hit provides range and surface normal. This is a starting point for simulated range/LiDAR sensors, but not yet a sensor model (no scan, noise, occlusion mesh or timing).

## Exercises
- Compare the moment of inertia of a box and sphere with equal mass and radius/half-width.
- Change one body's restitution and explain the difference in collision behavior.
- Implement a multi-ray fan sensor using World::raycast and plot hit distance versus angle.
- Measure stack drift, energy, and runtime versus v0.6 for a variety of initial rotations and heights.
- Add a distance joint and measure constraint error.
