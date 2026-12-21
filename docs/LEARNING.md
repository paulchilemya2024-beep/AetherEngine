# Engineering notebook — milestone 1

## Why a fixed timestep?
A renderer may run at 60 FPS or 144 FPS. Physics should progress at 120 Hz, so the engine accumulates elapsed wall time and takes fixed 1/120 s steps. A cap prevents a spiral of death after a long frame. Compare the fixed clock tests.

## Derive the integrator
Newton's law: F = m a. For one step h:
- a = gravity + F / m
- v_next = v + a * h
- p_next = p + v_next * h

Test a falling sphere in zero-collision space against p(t) = p0 + v0 t + 0.5 a t^2. Reduce h and verify the position error decreases. Explain why a numerical integration method differs from the exact equation.

## Derive an impulse
Given unit normal n from A to B and relative velocity vB - vA:
j = -(1 + e) * dot(vB - vA, n) / (inverse_mass_A + inverse_mass_B).
Apply -j*n*inverse_mass_A and +j*n*inverse_mass_B. Only apply it for approaching bodies. Verify conservation of linear momentum when external forces are zero.

## Your first three tasks
1. Add a test for unequal mass elastic collisions and check total momentum.
2. Add a benchmark scenario with spheres in a dense cluster and explain why sweep-and-prune degrades.
3. Add a second simulation scene: a ballistic launcher with measured range, then compare numerical and analytical results.

Don't skip these: being able to explain and modify the engine independently matters more than counting features.
