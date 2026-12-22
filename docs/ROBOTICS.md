# Engineering notebook — v0.3

## Constraints
A distance joint enforces C = |pb-pa| - L = 0. Point velocities include v + omega × r. Each solver row computes a relative velocity, bias = beta*C/dt, and the effective inverse mass along the row. Impulse = -(relative velocity + bias)/effective inverse mass. Ball sockets enforce three Cartesian rows; hinges add two angular rows perpendicular to the allowed axis. This is iterative velocity stabilization, not an exact positional solve.

A damped spring applies force along its direction: F = k(length-rest) + c(relative velocity). Equal and opposite forces and corresponding torques act on the endpoints. Stiff springs may require a smaller timestep or an implicit integrator.

## Arm kinematics
The base yaw chooses a vertical plane. With shoulder angle s, elbow e, link lengths a and b, radial reach is a cos(s)+b cos(s+e), and height above shoulder is a sin(s)+b sin(s+e). The forward model maps radial distance onto x/z by yaw. Inverse geometry uses the cosine rule for e, then s = atan2(y,r) - atan2(b sin(e), a+b cos(e)). Outside the workspace, project the requested radius to the feasible interval. One elbow branch is used.

## Differential drive
Wheel velocities are linear meters/second. Body speed v=(left+right)/2 and yaw rate w=(right-left)/wheelbase. When w is nonzero, integrate exact planar circular motion over dt; otherwise integrate a straight segment. Our convention: heading zero points along +x and positive heading turns toward +z.

## Planning and sensors
A* uses f(n)=g(n)+h(n). With unit four-connected grid moves, Manhattan distance is an admissible heuristic. Inflate obstacle AABBs by vehicle margin and half a cell to conservatively mark occupied cells. A* returns centers of cells, not raw clicked points. Waypoint controller rotates toward the next cell and then drives. LiDAR calls nearest-hit ray intersection at 72 evenly spaced headings. It is independent of the known-map planner.

## Your next three experiments
1. Click an unreachable arm target and explain why the arm cannot reach it. Verify the result using link lengths and measured tip residual.
2. Build a map with no route; verify that the planner reports failure. Add a gap and compare shortest path length.
3. Try different spring masses and damping; measure oscillation period and settling time. Compare against omega_n = sqrt(k/m).

Next, build an occupancy grid from LiDAR returns, rather than providing the geometry ahead of time. This is the next step toward autonomous perception.

## v0.9 physics-driven robotics
See PHYSICAL_ROBOTICS.md for the motorized two-link arm, bounded torque impulse, angular stops and depth ray sensor. The geometric IK lab remains separately available.
