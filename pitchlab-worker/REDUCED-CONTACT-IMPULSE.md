# Reduced COM and endpoint yaw impact response (artificial P08)

A finite **effective contact-point mass** is not an additional limb mass on top of the whole-body mass. This test checks a reduced instantaneous velocity map only. It is not motion generation, authored technique selection, a human measurement, or proof of general articulated contact. No protected Sites sources or inputs are copied.

## Model, fixed before candidate comparison

Given mass M (whole translation), effective world point mass m (0<m<M), COM velocity V, absolute shoe point velocity q and sphere surface relative velocity u, the same sphere impulse law is used in every profile. The ball receives J, the body point receives -J. The sphere rotates under the contact-offset torque and Coulomb-capped tangential impulse.

Without effective yaw, let x=q-V and K=(1/m-1/M)I3. The reduced coordinate map is

- ΔV = -J/M
- Δx = -KJ
- Δq = ΔV + Δx = -J/m

Optional endpoint-only yaw: for frozen arm r, a=z×r and yaw inertia Iyaw, define x=q-V-aω and K=(1/m-1/M)I3-aaᵀ/Iyaw. Admit only K strictly positive definite with specified numerical margin. Then Δω=-a·J/Iyaw, Δx=-KJ, ΔV=-J/M. The sum Δq remains -J/m. At the instant of impulse, the modeled yaw ledger and translation close separately. No roll/pitch joint/segment dynamics, simultaneous ground support impulse, or inferred angular momentum of unmodeled degrees of freedom is established. Do not infer a supported human contact has no ground reaction impulse from this artificial zero-external-impulse premise.

Energy is the sum of 1/2 M|V|², 1/2 xᵀK⁻¹x, optional 1/2 Iyaw ω², and sphere translational+rotational energies. The impulse energy change computed directly from velocities equals u·J plus the quadratic contact mobility term. The model admits only finite, conservative/dissipative impulse responses with same sphere velocity/spin, world-point velocity, friction, restitution, reduced-coordinate and momentum ledgers. Ball and COM positions do not jump. For the translational synthetic model alone, exact constant-velocity piecewise drift ends a tick at p0+v_pre τ+v_post(dt−τ). Yaw mode is restricted to τ=dt (no time extrapolation). Other force/time/geometry conditions are unknown.

The old omitted-COM proposal keeps V unchanged and only recoils the point. The worker requires a physically admissible baseline: both proposals therefore go through **the same** conservation admission guard. An invalid proposal is explicitly withheld with no committed state; it is not called a successful motion. The old missing-COM proposal's diagnostic residual is retained. This is a baseline wrapper for controlled comparison, not a claim that any real game currently withholds those contacts. The loss is the fraction of closing, in-scope verified contact opportunities withheld; open/unsupported inputs are reported separately. Candidate mode 1 splits the impulse as above. Negative controls include applying the entire point recoil again relative to the moving COM/yaw and shifting the COM impulse to the end of a fractional-time translational tick. Neither is admitted. Number of evaluated physical fixtures is separate from arithmetic proxy; one proposal + an impulse measurement for closing cases is counted, not CPU time.

## Independent check and limitations

The independent test constructs two free translating particles of masses m and M−m with matching total physical momentum and world point/sphere collision (these are mathematical equivalent particles, not anatomical mass assignments). It solves tangential impulse using bisection. In yaw mode a separate orthogonal-basis calculation diagonalizes K to check relative energy and modeled yaw torque, alongside the particle oracle for absolute impulse/point response. Distinct random seeds, mass ratios, 3D contact geometry, velocities/spin, and yaw arms test training vs holdout. Other tests check reflections/rotations and Galilean drift (translation only), separating contacts, zero friction, elastic normal restitution, alpha endpoints, and missing/invalid premises including nonpositive relative mobility.

No support equilibrium, support/ground impulses, whole-body joint limits, foot mesh timing, angular roll/pitch or postimpact recovery is certified. Effective mass, inertia and model scope need independent physical justification for real bodies. A finite internal collision solution is a necessary local check only. Final acceptance requires authoritative implementation, independent real simulation trace and all physical/regression guards.
