# Necessary-condition boundary velocity envelope (artificial)

## Scope and relation to earlier tests

This is a preflight **before creating a candidate path**, not a faster
approximation to the earlier PVA sample / rotating-point check. That check
uses a proposed curve and its discrete derivatives. Here only the boundary
states, fixed tick count/clock and hard speed/acceleration caps of the **same
material point** are used to prove that *no discrete path* can satisfy the
specified boundary under those caps. This rejects an impossible boundary; it
never admits a candidate, relaxes a guard, retimes a trajectory, or declares
physical feasibility.

An unlocked endpoint, unconfirmed entry state, unknown clock or changed
material point fails to supply the premises and falls through to the
original exact path. Alternate endpoints, times or contact modes are
different candidates requiring their own proof. If a simulation enforces
continuous-time constraints in addition to its fixed-tick tests, those
constraints and all of its support, joint, force, contact, ball, collision,
and recovery checks remain required. No body or force model is included.

All dimensions and bounds here are synthetic engineering test inputs. No
private game implementation, archive, human motion data, or calibrated
human limit is used.

## Mathematical rejection witness

Let x[k] be one material point position, and let v[k] =
(x[k]-x[k-1])/dt, with actual preceding finite-difference entry velocity
v[0], guaranteed final finite-difference velocity v[n], and D=x[n]-x[0].
Assume n fixed positive intervals of equal duration dt, including the
guarded final interval. Let ||v[k]|| <= V (including v[0]), and
||v[k]-v[k-1]|| <= H=A*dt for k=1,...,n.

Immediate necessary conditions are

- ||v[0]|| and ||v[n]|| <= V;
- ||v[n]-v[0]|| <= n H;
- ||D|| <= n dt V.

A stronger condition follows from writing d[k]=v[k]-v[k-1]:

D/dt = n v[0] + sum(k=1..n) (n-k+1) d[k].

Subtract (n+1)/2 times sum(d[k]) = v[n]-v[0], to center the
coefficients. By the triangle inequality,

||D/dt - ((n-1)/2)v[0] - ((n+1)/2)v[n]|| <= H floor(n^2/4).

This is a vector-norm bound, independent of a trajectory basis or angle.
For any unit direction u, each projected velocity must also satisfy

u.v[k] <= min(V, u.v[0]+kH, u.v[n]+(n-k)H).

The sum of these upper bounds multiplied by dt bounds u.D from above; use
-u to bound from below. The lesser of the increasing and decreasing affine
lines changes at most once, and clipping each affine sum to V uses one
further integer split and an arithmetic-series sum. Thus the bound does
not scale with n. We use at most six input-derived, rigid-equivariant
directions. Additional directions may discover other impossible boundaries,
but an inconclusive directional test is never an acceptance.

Caps are expanded by the same tolerance used for the independent reference,
and violations require a further conservative scale-relative margin. A
near-boundary inequality or unknown premise goes to the original exact
path, not to a claimed reject. The discrete formulas do not assume smooth
kinematics, constant acceleration, or a particular contact technique.

## Independent verification

For each candidate boundary, an independent artificial polynomial
construction uses closed sums to place each x[k] and reconstructs the
actual finite differences. Speed and acceleration maxima with explicit
numerical edge uncertainty define pass/reject/unknown. This reference
does not call the preflight or envelope formula. It is one exact sampled
candidate, not an existence oracle for all possible trajectories.
The general necessity proof above is independent of this family.

The tests additionally compare the O(1) scalar sum with explicit iteration
on 2,400 varied cases and test 1,000 independently generated feasible
velocity-sequence witnesses whose acceleration and speed are verified
step by step, checking no rejection. They exercise transformed inputs,
missing premises, exact limit/near-limit conditions and queue identity.
Each worker row verifies all reference classes match exactly. A false
reject includes rejecting any reference pass OR uncertainty; a false pass
includes passing any reference reject OR uncertainty. This conservative
preflight issues only reject or exact, never pass.

Training and holdout each use 20 independent seeds with ten distinct
recipes: feasible, centered-moment impossible, velocity-difference impossible,
distance impossible, speed-clipped projection, projected edge,
speed-cap tangent, unlocked exit, candidate-family-limited and endpoint-speed
impossible. Local held-out reference outcomes are 20 pass, 160 reject,
20 unknown.

| Held-out, 200 conditions | Exact only | Basic + centered moment | Add projection envelope |
|---|---:|---:|---:|
| Exact path invocations | 200 | 113 | 85 |
| Exact sampled ticks | 19,501 | 11,095 | 8,382 |
| False rejects / false passes | 0/0 | 0/0 | 0/0 |
| Classification mismatches | 0 | 0 | 0 |
| Median wall time per 200 (ms; informational) | 25.56 | 15.22 | 11.96 |

The final mode avoids 115/200 (57.5%) exact invocations and 11,119/19,501
(57.0%) exact sampled ticks under these intentionally varied artificial
conditions. It leaves 45 of the reference rejects to exact checking, as
well as ALL passes/unknowns. The projection adds 28 avoided invocations
beyond the simpler bound; the worker loss is the fraction of exact
invocations (not an additive budget across different work kinds).
This number measures avoidable calls in the candidate pipeline only.
The worker itself still runs the independent exact oracle to verify
the proposed shortcut. Timing is from Node v24.24.0, seven alternated
batches of fifteen repeated traversals after warm-up, median per
traversal; hardware-dependent and not an eligibility criterion.

## Integration checklist (not integrated)

1. Identify a high-cost protective landing candidate before path construction.
   Use its exact same-point entry velocity derived from realized position
   samples (no stale owner/clock), guaranteed final velocity, displacement,
   time horizon and existing hard sampled caps.
2. Reject only that candidate if the certificate's premises and a strict
   necessary-condition violation are confirmed. If the boundary is a
   range rather than a fixed value, do not substitute its nominal value.
3. On inconclusive/unknown, call the original exact candidate evaluator.
   Do not skip any subsequent support/ground/joint/load/contact/ball guard.
4. Compare identical candidate inputs/first violations, guard classifications,
   exact evaluator count and simulated sampled tick count, recovery and
   next action, and end-to-end time; independently verify no false rejection
   including numerical uncertainty. Report measured actual savings; do not
   extrapolate this synthetic matrix to the game.

## Reproduction

```sh
node --test pitchlab-worker/boundary-velocity-envelope.test.cjs
node pitchlab-worker/boundary-velocity-envelope-benchmark.cjs
node pitchlab-worker/run.cjs
```
