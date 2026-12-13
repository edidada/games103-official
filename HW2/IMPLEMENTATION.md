# Original 2021 cloth simulation - public self-study work

The official two-page handout allows either implicit integration or PBD. Both
exercise scripts are implemented here. Their original Start/grid construction,
edge sorting, rest lengths and initial velocities are preserved. The original
21x21 grid, 32 iterations, dt=0.0333, damping=0.99, mass=1, spring_k=8000 and
rho=0.995 remain unchanged. Vertices 0 and 20 stay pinned.

The implicit method damps velocities, predicts positions, evaluates inertia,
gravity and equal/opposite edge energy gradients, then uses the handout's
diagonal approximation with Chebyshev history. The first iteration has omega=1,
the second 2/(2-rho^2), and later iterations 4/(4-rho^2*previous_omega).
The final projection corrects velocities relative to the predicted positions.

PBD performs damped gravity integration and 32 simultaneous Jacobi strain
projections. Each projection starts fresh accumulators; positions use the
specified 0.2 self weight, and velocities receive every position correction.
Both methods project free vertices onto the sphere of handout radius 2.7 and
correct velocity by displacement/dt, without friction. An exact sphere-center
collision uses an upward fallback normal; a collapsed edge uses its original
grid direction. The original cloth transform is identity, so the original
scene's local cloth coordinates and world sphere center coincide.

The original package is downloaded from the exact official HW2 README link and
retained as cloth.unitypackage. The package script replaces only implicit_model.cs
and PBD_model.cs; the original sphere/camera interaction script, scenes, shader,
materials and GUIDs are unchanged. Start and sorting methods are token-checked
against the original scripts.

GitHub Actions compiles these exact component files using an explicit numerical
adapter. Independent double-precision energy differences, free fall, Jacobi and
sphere contact oracles cover arithmetic; four 360-frame full-grid trajectories
include the original sphere location and a separately labeled deterministic
moving-sphere scenario. Actual strain, speed, contact and pin errors are saved,
including unfavorable values. Numerical checks do not execute Unity, mouse
dragging, rendering, asset import, mesh normals/bounds updates or event dispatch.

For Unity review, import self-study-lab2.unitypackage and open cloth.unity. The
original scene enables the implicit script and disables PBD; enable exactly one
when comparing them. Check draping, both anchors, sphere dragging and camera
controls in the actual engine. Engine acceptance and formal submission remain
pending; no student identity or SmartChair submission is fabricated.
