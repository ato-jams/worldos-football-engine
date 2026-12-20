# Post-impact sampled-history consistency

## Public numerical evidence

This independent adapter uses the already-public `ball-core.cjs` unchanged.
All 3D point poses, velocities, masses, initial ball states, sample angles,
support observations and timing are artificial. No private game files,
archive records, human trajectories or technique labels are used.

A single instantaneous point collision at fraction u of a 480 Hz frame is
computed by the shared ball model (step to u, actual strike, step through
the remainder). It preserves position, velocity, spin, quaternion, clock
and event history; verify exactly one body event, linear momentum balance,
spin impulse residual and Coulomb bound. The contact proxy follows a
piecewise linear trajectory to and from that actual impact. Its discrete
frame-average velocity is not generally its instantaneous recoil velocity.
A second point proxy and rotating rigid reference offset provide two
independent kinematic histories. The landing flags are artificial input
observations, not simulated or inferred support forces.

## Numerical oracle

The raw endpoint pose samples are input for both approaches. The reference
computes each foot's history directly from three consecutive observed
samples (not from the candidate seed), using position differences divided
by dt, wrapped yaw differences, pitch differences, and second differences
of the entry velocities. The reference landing events are reconstructed
from each raw airborne-to-grounded transition. To preserve a common
ball integrator, it advances the complete actual end-of-impact ball state
twice using the unchanged public numerical core. This is an independent
kinematic **history oracle** but not a separate ground-truth dynamics
model.

Candidates reconstruct the boundary seed and then use the **same** sample
commit for the next two frames. No position, ball or outcome is changed.
The threshold 350 m/s² is an engineering test for discrete material-point
acceleration, not calibrated human physiology. A false pass is a candidate
next-frame boot acceleration <=350 whose independently reconstructed
reference value is >350; a false reject reverses that inequality. Both
are counted per foot and frame. Landing chronology mismatch is a count
per episode, comparing exact tick/leg event arrays. The residuals for
linear and angular quantities are reported separately with SI units.
Passing this toy test means correct sampled state transfer, not physical
validity of a player movement.

## Profiles, fixed matrix

| Mode | Boundary seed input |
|---|---|
| 0 | Counterfactual partial reconstruction: old two-foot histories with instantaneous recoil replacing striking point's sampled velocity |
| 1 | Commit both material-point sampled velocities |
| 2 | Additionally commit both origin and orientation entry velocity/acceleration histories |
| 3 | Additionally commit the separate carried yaw/pitch rate history |
| 4 | Additionally commit the observed landing-transition chronology |

The partial baseline is a specific artificial comparison, not a claim of
byte-identical behavior in any downstream engine. Ball state is the full
actual outcome in **every** profile. None of the modes publishes a
player plan or performs another collision/impulse.

16 disjoint training and 16 disjoint holdout seeds each materialize five
subtick fractions (0, .0625, .375, .8125, 1), covering both contact legs,
moving/stationary vertical ball states, spin, near-wrap angle trajectory,
different sampled velocity changes and landing timing. 160 distinct
materialized collision scenarios, 5 profile evaluations/recipe.
Deterministic worker repeats double the 160 profile-fixture cells.
Additional unit tests use independent seeds, explicit recoil-versus-
difference comparison, paired rigid transforms, and no source mutation.
No hosted matrix shards: local worker completed the finite comparison
in roughly 1.3 seconds serially.

The loss is an engineering diagnostic: 1000 times guard-classification
mismatches plus 20 times landing mismatch plus the three velocity residuals
(using SI numeric values) and normalized acceleration residuals (divided by
350). It is **not** a physical energy/function of commensurate units. The
worker's hard guard checks the actual numerical ball trajectory,
momentum, spin, friction, finite results and actual contact count on every
profile. The report includes erroneous predicted guard outcomes as
diagnostic loss, not as an authorization to commit. Regardless of
candidate eligibility, downstream adoption requires zero false passes,
zero false rejects, zero landing mismatches and all six history residuals
within 1e-8 in this exact numeric test.

## Local diagnostic

| Holdout, 80 episodes | Mode 0 | Mode 4 |
|---|---:|---:|
| False passes | 16 | 0 |
| False rejects | 11 | 0 |
| Maximum next material-point accel residual (m/s²) | 360.000000000015 | 1.39e-13 |
| Maximum origin entry accel residual (m/s²) | 387.042458 | 2.27e-13 |
| Maximum angular accel residual (rad/s²) | 460.800000 | 5.68e-14 |
| Landing chronology mismatches | 21 | 0 |
| Ball parity | all | all |
| Diagnostic loss | 347.7951977 | 1.79e-16 |

Motion/forces are artificial and only the numerical consistency is
established. The downstream integration must source the actual previous
and final contact-tick poses and all causal histories from the same
physical step; if prior samples or an actual contact are unavailable,
return unknown rather than inventing them. Verify exact ball state,
per-leg translation and angle histories, event/owner identities,
post-impact acceleration guard verdicts and subsequent physically
realized support/load/collision/next-action against the authoritative
engine. This test does not replace solver, support, collision, recoil
trajectory, joint constraints or regression validation.

```sh
node --test pitchlab-worker/post-impact-discrete-seed.test.cjs
node pitchlab-worker/run.cjs
```
