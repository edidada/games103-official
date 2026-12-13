# Angry Bunny public self-study implementation

The original 2021 handout and Unity package are retained unchanged. The two files
under `Scripts/` replace the matching script payloads in that package. Basic
dynamics use velocity-first leapfrog/symplectic updates, gravity, the original
decay factors, a normalized quaternion update, the average of penetrating and
closing mesh vertices, world-space inertia and a coupled contact impulse for the
original floor and wall. Coulomb tangential scaling uses a friction coefficient
of 0.5; zero tangential speed has an explicit finite branch. The initial angular
velocity is (0,2,0), and L/R are single-press launch/reset controls.

The bonus integrates the original particle velocities, projects contacts against
both planes, fits the translation and covariance transform, applies the original
provided polar-decomposition algorithm, then corrects velocities when projecting
back to a rigid shape. Its original horizontal launch speed is retained. The
original scene enables the basic component and disables the bonus; toggle those
two components in Unity to view the bonus separately.

GitHub Actions compiles these exact component files with an explicitly separate
.NET numerical adapter. Analytic contact/momentum/control checks and 360 frames
for every raw OBJ vertex test the arithmetic and algorithms. The adapter is not
the Unity engine: it does not validate asset import, normal/bounds updates,
rendering, actual event dispatch or the original scene's interactive behavior.
Neither a successful numerical check nor a structurally valid package completes
the full Unity scene acceptance.

The generated `self-study-lab1.unitypackage` preserves the original scene, mesh,
materials and GUIDs; exactly two script payloads change. Package metadata checks
this property. Import it in a compatible Unity project, open `bunny.unity`, and
check initial spin, L launch, floor and wall contacts, R reset and the separate
bonus component. Unity runtime verification and formal submission are pending;
no person name is invented for the package and no course email is sent.
