# Original Bouncy House FEM implementation

The official package and handout are preserved. The handout prints a due date of
01/03/2021 while the repository README says 22.01.03; this work follows those
archived resources without asserting a newer course edition. Only FVM.cs is
replaced in the generated self-study package. The original SVD, 400-node / 1389-tet
house, coordinate transform, all-face render mesh, scene, camera and materials
remain unchanged.

For each tet, Dm has columns x1-x0, x2-x0 and x3-x0, embedded in an invertible
homogeneous 4x4 matrix. Its inverse and positive reference volume abs(det(Dm))/6
are cached. The current deformation gradient is Ds*inv(Dm). Direct StVK uses
G=(F^T*F-I)/2, S=2*stiffness_1*G+stiffness_0*tr(G)*I and P=F*S. Columns of
-volume*P*inv(Dm)^T give forces 1-3; force 0 is their negative sum. Reference
orientation is retained in the inverse while physical volume is positive.

The public usePrincipalStretchStress Inspector flag enables the bonus. The exact
original approximate SVD gives F=U*diag(s)*V^T. Signed stretches are retained,
including inverted inputs. With e_i=(s_i^2-1)/2 and trace=sum(e_i), the principal
derivative is p_i=s_i*(2*stiffness_1*e_i+stiffness_0*trace), and P=U*diag(p)*V^T.
Zero, rank-deficient and inverted deformations use the original SVD too. No
direct-stress fallback is used for bonus inputs. Numerical comparison reports
the original SVD's error. The numerical adapter uses Unity's comparison-select
Mathf.Max behavior, including ordered NaN and signed-zero behavior, as verified
against Unity's official C# reference source. The initial .NET MathF.Max mapping
was incorrect for the original SVD's zero-pivot guard; that failed run is retained
as evidence, not presented as a solver success.

Original dt=0.003, mass=1, stiffness_0=20000, stiffness_1=5000, damp=0.999 and
10 substeps per Update are retained. Each substep resets gravity, accumulates
elastic forces, updates/damps velocities, smooths them, integrates positions,
and resolves contact with the original floor y=-3. Coulomb friction and normal
restitution are both 0.5. A zero tangential speed has a finite sticking branch.

Smoothing blends half of each velocity with half of the tet-incidence-weighted
neighbor average. Every tet contributes its other three vertices, using the
provided V_sum/V_num arrays without a separate adjacency graph. Contributions
are accumulated before any velocity is changed. Isolated vertices are retained.
Repeated neighbor incidences remain weighted; on irregular topology smoothing
does not generally preserve total linear momentum. Elastic-force balance and
torque are tested before damping/smoothing.

The starter checks Space inside every substep, adding 0.2 to each vertical
velocity. Its ten checks in one Update are retained. The numerical jump test
explicitly supplies one frame of key-down, so all ten substeps see it. This is a
test input, not Unity keyboard-event verification.

Actions compiles the exact FVM and the unmodified original SVD with an explicit
Unity numerical adapter. Independent double scalar-energy finite differences
check stresses and forces, including inverted/rank-deficient inputs; analytic
checks cover smoothing, integration and contacts. Original full-house drop and
jump trajectories run both stress modes, saving actual volume ratios, energies,
inversions, contact counts and final meshes without hiding unfavorable results.
These checks do not execute the Unity engine, import assets, render, validate
normals/bounds, or prove an inversion barrier / physical accuracy.

Import self-study-lab3.unitypackage in a compatible Unity project and open
Assets/Scenes/SampleScene.unity for engine review. Compare the Inspector flag,
drop/contact, Space and camera interaction. Unity scene acceptance and formal
SmartChair submission are pending; no identity or formal score is fabricated.
