# Fixed shoe-normal impulse and simultaneous floor normal reaction

This artificial, bounded inner numerical oracle concerns the repeated **scalar floor reaction** evaluation inside a sustained contact candidate, *not* the outer contact-mode/trajectory search. It does not establish valid shoe geometry, contact duration, continuous force, touchdown, recovery, biomechanics, full-body articulation, or multi-contact feasibility. It uses the public ball core's impulse operation and a translating finite-mass patch. No private production code, trajectory, body data or research records are included. The input normal impulse is prescribed for testing; an arbitrary trial impulse is often physically inadmissible.

## Model and root

SI units. Let the sphere mass be m, radius r, moment I; patch effective translation mass M; unit patch normal n; vertical unit z; relative material velocity pre at the candidate contact; shoe coefficient mu; and prescribed nonnegative normal impulse jn. Define:
- a = pre - (pre·n)n (m/s), t = z - (z·n)n (dimensionless)
- kt = 1/m + 1/M + r²/I, cap = mu*jn (N s)
- U(G) = a + t G/m, for nonnegative floor normal impulse G.
- J(G) = jn n - min(cap, |U|/kt) U/|U|, with zero tangential impulse at U=0.
- F(G) = m*vz + J(G)·z + G.

For a resting sphere on a fixed level frictionless instantaneous floor, require G>=0, F>=0, G*F=0 (floor normal complementarity). Free space gives G=0 without imposing a floor. A descending floor collision, rotating or articulated body, deforming patch, multiple contact or simultaneous realistic floor friction is outside this oracle. Positive G is not proof of sustained contact, or a new impact.

The tangential impulse projection has positive semidefinite derivative with spectral norm <=1/kt (stick derivative=1/kt; slip tangent orthogonal to U has derivative cap/|U|<=1/kt; the radial derivative is zero). Thus F'(G) >= 1 - |t|²/(m kt) = L > 0 where smooth. The same bound holds across branch transitions; F is continuous and has a unique positive root when F(0)<0. No root iteration is needed when F(0)>=0. The unconstrained stick root is -(m*vz+jn*nz-a_z/kt)/L. Use it only when nonnegative, within the sticking branch, and satisfying residual tolerance. Otherwise -F(0)/L is a guaranteed upper bracket in exact arithmetic and the derivative above supplies a safeguarded Newton step within the bracket. Stop with explicit residual guard; failure is unresolved. Floating-point slack is engineering tolerance, not interval arithmetic. Positions are never changed. The final floor impulse roundoff correction is applied via the public sphere impulse method and its difference from the numerical root is measured.

## Evaluation contract

Baseline is initial bracketing and fixed 36-step scalar bisection (no continuation of an already completed task). Candidate is direct stick branch plus safeguarded Newton. Independent reference uses full relative velocity construction and 100-step bisection; it is a simulated numerical reference (double precision), not physical measurement. Both profiles must produce the same impulse, post-impulse ball velocity, spin, patch velocity, normal/tangent bounds, floor complementarity, linear momentum incl. floor impulse, spin angular momentum and same energy/non-compression admissibility classification vs reference. Prescribed jn need not satisfy admissibility; a rejected trial must stay rejected. Worker ok means numeric parity plus shared physical checks, not that the arbitrary trial itself was admitted. Unsupported inputs are explicitly unknown, have no verdict, and do not affect the relative loss (0 calls both profiles).

The fixed 512 training and 384 independent holdout rows include resting sphere, free sphere, and unknown regimes. Different fixed synthetic seeds per split; selected independently of candidate parameters. Cases vary n_z including nearly vertical/horizontal, azimuth, effective mass, pre-relative closing speed, initial slip and spin, floor vertical velocity near 0, normal impulse including 0, Coulomb bound and true/slip/no-ground modes. Counts of rejected/accepted prescribed impulses, false accept/reject and residuals are reported separately. Rotation of the entire pose/velocity around the vertical axis and determinism are tested. Loss counts scalar response evaluations, **not** wall time or gameplay speed. This is the same scalar relation as a sustained shoe/floor solve in a restricted point-mass model; integration in an authoritative body solver must separately validate contact geometry, release/continuation, force/acceleration constraints, support and joint state, total solve cost, and regression.

Run node --test pitchlab-worker/fixed-normal-floor-impulse.test.cjs. A single candidate is sufficient; no AI/service/API keys or private fixtures.
