# Necessary coupled terminal COM/capture reachability (artificial)

## Purpose and nonduplication

A preparatory single-support transfer can require BOTH projected COM
position and extrapolated capture position to lie within the same support
region at a specified time before a swing leg is released. Is this joint
criterion even possible under bounded horizontal acceleration and sampled
velocity, from the actual current position/velocity? This check rejects
only a strict impossibility witness before path generation. It differs
from the earlier COM/ankle reach disks (free terminal position, no terminal
velocity criterion) and fixed endpoint position/velocity prefilter: terminal
position AND velocity remain unknown, linked through a capture equation.
Separate plausible projections of COM and capture do not imply a common
terminal state exists.

The following is a standalone synthetic two-axis relaxation, not a body,
force-distribution, contact, or balance model. No private game source,
state, archive, human measurement or human feasibility claim is included.

## Fixed model and force upper bound

Use actual horizontal p0 and v0, positive fixed dt and n remaining steps,
with a constant within-step acceleration vector a[k] and these exact
updates:

    p[k] = p[k-1] + v[k-1]*dt + .5*a[k]*dt^2
    v[k] = v[k-1] + a[k]*dt

This is the trapezoidal position update (mean of adjacent sample
velocities), NOT the semi-implicit update p[k]=p[k-1]+v[k]*dt.
The terminal capture projection is c = p + tau*v, with
tau = sqrt(max(0.35, terminalHeight)/g) for this test.

A conservative actual NET horizontal acceleration norm upper bound
A is required for each step. If the horizontal ground reaction is
guaranteed bounded by both m*commandAccelerationCap and mu*Nupper, drag
acceleration has norm <= Dupper, and there are no unaccounted horizontal
impulses/forces, then by the triangle inequality

    A = min(commandAccelerationCap, mu*Nupper/m) + Dupper.

Nupper is a proven total normal-force upper bound, not a nominal or
average support load. If the command cap does NOT bound the realized
force, or if actual motion has additional forces, this formula is not
valid without corresponding conservative terms. A known actual sampled
horizontal velocity norm cap V (including entry) is also required in
this adapter, not a target/desired speed. No cap is relaxed.
Only if the actual state, update, clock/horizon, net force/drag/velocity
bounds, fixed support region and terminal capture height are verified
can a certificate reject. Unknown values or ownership/phase mismatch
send the candidate to the original exact evaluator.

The synthetic fixed support region is an oriented rectangle used for
both p and c; a conservative outer rectangle of an actual obligatory
support region could also be used. Do not introduce a new required
criterion or substitute a nominal support region if actual position
or capture constraints differ or are not simultaneously required.
Separate required regions would require separate certified projections.

## Exact directional outer bound before path generation

Let T=n*dt, d a unit support direction, and write p,v,c for projections
on d. Then

    p[n] = p0 + T*v0 + dt sum(k=1..n) (T-(k-.5)*dt) a[k]
    c[n] = p[n] + tau*(v0 + dt sum(k=1..n) a[k]).

For any real weights wp,wc (including opposite signs), the mixed
projection q=wp*p[n]+wc*c[n] has free-motion center

    q0 = (wp+wc)*(p0+T*v0) + wc*tau*v0

and a necessary enclosing interval q0 +/- B, where

    B = A*dt sum(k=1..n)
            abs((wp+wc)*(T-(k-.5)*dt) + wc*tau).

This follows from the triangle inequality; with independent bounded
scalar acceleration samples its support is exact if ignoring the speed
cap. Because the coefficients form an arithmetic sequence, sumAbs is a
constant-work split at the sign crossing: if x+i*d is increasing,
subtract twice the sum of negative terms from the total arithmetic
sum (reverse for descending terms; zero slope separately). No candidate
trajectory is generated.

If the required one-direction support interval is [C-H,C+H] for both
position and capture, the mixed projection must lie in

    [(wp+wc)*C - (abs(wp)+abs(wc))*H,
     (wp+wc)*C + (abs(wp)+abs(wc))*H].

If this interval is disjoint from the reachable outer interval, then
NO terminal state can meet both support criteria. Testing wp=1,wc=0
and wp=0,wc=1 only checks them separately. Mixed sign weights test the
shared velocity and boundary constraints; this worker additionally
uses (-1,1) and (tau+k,-k) for fixed k fractions of T. The latter are
proportional to p[n]-k*v[n] and are normals to the acceleration segment
generators at different time-to-go values. A finite selection is a
necessary test, not a complete direction search.

### Additional valid sampled speed outer bound

Trapezoidal integration implies, for ws=wp+wc,

    q = ws*(p0+dt*v0/2)
        + ws*dt sum(k=1..n-1) v[k]
        + (ws*dt/2 + wc*tau)*v[n].

Each v[k] lies in
[max(-V,v0-k*A*dt), min(V,v0+k*A*dt)]. Dropping coupling between
these sample velocity intervals yields another enclosing interval for
q; choose each upper or lower bound according to the sign of its
coefficient. Clipped arithmetic sums cost constant work. Intersect this
outer interval with the acceleration-only outer interval. Neither
relaxation is an acceptance test. All axes and cap comparisons use
conservative pad/strict margins; a close equality does not imply rejection.

## Independent oracle and artificial conditions

A separate oracle propagates a 2D convex reachable polygon in scalar
(position,velocity) each tick: apply the actual affine update and
Minkowski sum with the bounded acceleration line segment by convex
hull, then clip by the actual sampled velocity cap. Transform the
resulting polygon to (position,capture), then clip against the
required support projection rectangle in that plane. Apply independent
small inward/outer perturbations to classify strict possible,
uncertain, impossible. It does not call either closed-form support
bound. The hull and clipping are numerical approximations; a relaxed
projection pass in both axes is NOT a proof of 2D/whole-body feasibility
with shared accelerations and all actual contact/force/joint constraints.
The word pass in the worker report is this projected reference class,
not success or balance. The preflight never returns pass.

Independent tests compare absolute arithmetic sums to explicit
coefficient sums (2,500 cases), all vertices of 350 separately
propagated speed-clipped polygons to the closed-form outer bounds,
and explicitly constructed bounded 2D actual acceleration and
velocity sequences (1,600 cases) with terminal p/c in support. Also
test sign, rotation, reflection, translation, unknown premises,
zero acceleration and boundary uncertainty. A known failure case with
zero entry speed, very small terminal support interval near 0.4*A*T^2,
and relatively ample V has both position and capture individually
reachable; simultaneous support would need nearly zero terminal
velocity, for which the displacement is substantially smaller.
The mixed projection rejects without requiring a particular control.

20 independent training and 20 holdout seeds each with 14 recipes =
560 artificial conditions. Recipes cover static and moving states,
both sides, position/capture individual failures, joint-only failures,
sampled velocity-limited outcomes, force-limited versus command-limited
net bounds, drag allowance, zero-acceleration uncertainty, unknown
height and initial speed guard.

| Held-out 280 conditions | Exact-only | Individual projections | Coupled projections |
|---|---:|---:|---:|
| Exact polygon evaluation calls | 280 | 166 | 100 |
| Exact scalar propagation steps | 32,596 | 19,519 | 10,603 |
| False reject / false pass | 0/0 | 0/0 | 0/0 |
| Classification disagreements | 0 | 0 | 0 |
| Median synthetic pipeline time, ms | 734 | 653 | 214 |

The projected oracle's 60 pass, 200 reject, 20 unknown outcomes are
identical. Full mixed projection avoids 180/280 exact calls (64.29%)
and 21,993/32,596 propagation steps (67.47%). The mixed tests add 66
strictly rejected candidates beyond independent p/c projection checks.
Unknowns and all reference passes go to exact. False rejection includes
rejecting a reference uncertainty as well as pass; false pass against
reference reject OR uncertainty is also prohibited. Loss is the fraction
of exact evaluation calls, NOT a mixed resource budget. Worker runs the
oracle on every candidate to verify parity, including those a deployed
prefilter would skip; oracle verification calls are not counted as savings.

Timing is informational: Node v24.24.0 on local synthetic matrix, 3
alternated once-through batches after one warm-up each, median per
traversal. The computationally more expensive reference is a convex
polygon solver for the relaxed projection, NOT the actual game search;
its savings cannot be extrapolated to gameplay or hardware. The sample
distribution intentionally exercises many proven rejections; no game
acceptance rates are inferred.

## Integration checklist (not integrated)

Use before constructing a preparatory transfer candidate only when
both position and capture are required at that instant. Derive from
realized same-state p/v, actual update, fixed decision horizon and
support region, actual total horizontal force/drag bound and
actual sampled velocity cap, and known terminal capture height.
Reject only that candidate when the certified outer-set intersection
is empty; do not change requested support state, force caps, body
positions, ball contacts or any downstream checks. If uncertainty,
keep exact. Compare actual candidate identities, exact search
counts/ticks, all guard results, selected solution and subsequent
contact/force/recovery/next action and measured end-to-end cost.
A model can still lack a required multi-phase transfer even if this
necessary geometry finds no contradiction; implement and validate
that motion separately. No full-body feasibility admission.

```sh
node --test pitchlab-worker/capture-joint-reachability.test.cjs
node pitchlab-worker/capture-joint-reachability-benchmark.cjs
node pitchlab-worker/run.cjs
```
