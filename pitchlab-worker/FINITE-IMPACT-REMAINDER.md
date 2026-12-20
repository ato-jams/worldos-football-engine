# Finite-impact remainder closure: a bounded P08 numeric oracle

The public ball solver already supplies the finite effective-mass strike impulse and splits time via step. This test isolates what follows a **known** TOI: the contact patch was translated to its preimpact endpoint before the impulse, but momentum conservation specifies a changed velocity. Does integrating that returned recoil over only the remaining duration close the piecewise trajectory? The mass is an independent translating point mass, not a foot skeleton, player mass, supported articulated body, or fitted human value.

## Scope

- Artificial fixed-normal, translating tangent patch and a spinning sphere in vacuum, or on a level frictionless ground plane with no vertical impulse or velocity.
- Input azimuth, normal elevation (free case), speed/slip/spin, effective mass, restitution, friction, step duration and TOI fraction; endpoint, near-endpoint, fractional, and separating initial tangency cases. All data generated synthetically.
- Unsupported rotating patch, articulated support, multiple-contact and ground with realistic friction are marked **unknown**, not a physical pass. No scene collision discovery, full mesh nonpenetration, recovery, force/load or human motion claim.
- No actual source excerpts beyond using the already public ball-core.cjs, private archive, production fixtures, or calibration.

## Contract and guards

The preimpact sphere state and actual contact patch are evaluated at the same TOI tau. The independent closed-form oracle derives impulse from scalar normal mobility and tangential mobility including sphere inertia, plus equal/opposite mass velocity change. Shared hard guards check ball position/velocity/spin, reaction velocity, event count/time, total linear and orbital + spin angular momentum at impact, kinetic energy nonincrease, Coulomb cone and restitution. The artificial preimpact gap must be nonnegative.

The old comparator commits a patch endpoint using incoming velocity over the whole timestep. Candidate commits the incoming path only through tau, then uses strike.bodyVelocity over the physical remaining time. Neither profile modifies ball position directly. Track signed separation and path error continuously for this linear model, using 17 checks including both endpoints and an independent analytic classifier. pathPass requires both local clearance and agreement with the recoil trajectory within 1e-9 m. Explicitly count false accept/reject against the analytic classifier of each evaluated profile and lost feasible reference instances. Old-style endpoints are not physically passed: worker ok only indicates that common numerical impulse and ball guards passed. Loss in mm combines maximum patch path discrepancy and maximum negative gap. Unsupported rows carry no claim and no loss.

Fixed public seeds form 128 training and 96 holdout fixtures (64/48 supported; 64/48 unknown). One candidate is justified; candidate counts do not equal game development loops. Operation counts report step/strike calls and path evaluations, independent of wall-clock timing.

Run locally: node pitchlab-worker/finite-impact-remainder.test.cjs. Engine CI discovers the test. The fixture file persists independently of the queue ledger. This bounded oracle is only a necessary check; actual game integration must separately solve recoil with support, mesh and other constraints, and reject/replan when infeasible.
