# Necessary discrete angular braking excursion (artificial)

## Scope

Reject a fixed-horizon candidate **before** constructing or evaluating its
trajectory when even maximum angular braking cannot keep the actual
angle inside the candidate's fixed admissible range. This is a new
necessary condition on an angular state and all its future acceleration-
bounded controls, not the previous fixed endpoint velocity-envelope
certificate for a material point. Unlike the prior touchdown-rate parity
check, it does not compare two rate sources: it requires the **actual**
same-state rate as a premise.

No private game source, human motion, support-force data or calibrated
human limit is used. There is no physical-feasibility admission from this
test, even if a braking path is numerically possible. Other joint,
contact, ground, load, ball and recovery guards remain unchanged.

## Derivation

Consider an unwrapped scalar angle theta[k] and signed angular velocity
omega[k], on a fixed interval of length dt. The actual update under a
target rate is

    omega[k+1] = omega[k] + clamp(target[k] - omega[k], -alpha*dt, +alpha*dt)
    theta[k+1] = theta[k] + omega[k+1]*dt

The angular slew magnitude is at most alpha*dt, independent of the target.
Let s = sign(omega[0]), v = abs(omega[0]), h = alpha*dt. For positive signed
velocity toward the upper bound, or negative toward the lower bound after
multiplying by s, every valid control satisfies

    s * omega[j] >= v - j*h.

For j=1,...,m where m = min(H, floor(v/h)) and H is the fixed number of
remaining steps, all these lower bounds are nonnegative. Including a
possible zero last term is harmless. Sum the semi-implicit increments:

    s * (theta[m] - theta[0]) >= dt * m * (v - (m+1)*h/2).

The right-hand side is the cumulative *necessary* outward excursion
before the maximal braking trajectory ceases to move outward (or before
the finite horizon ends). For h=0 it is H*dt*v. For v=0 or stop in one
tick it is zero. Compare strictly against the signed available angle
gap (upper-theta or theta-lower). The discrete sum uses constant work
regardless of H. For a shortened horizon only this shortened sum is
valid. The known maximum slew is expanded and outward rate reduced by
rounding allowances; a separate angle/horizon margin is required for
rejection. Equality or numerical uncertainty is not a rejection.

The continuous stopping-distance formula v^2/(2*alpha) is **not** this
discrete lower bound. It counts displacement before the first discrete
rate update; it may reject reachable angles. For instance, v=1 rad/s,
alpha=125 rad/s^2, dt=.01 s: the next rate can already be zero, so
the minimum excursion is zero, while the continuous formula gives .004
rad. A .001-rad gap is not impossible in the stated discrete system.

## Strict premises and fallback

The angle, angular rate, interval bounds, slew cap, time and horizon must
refer to the same realized angular coordinate, state ownership and exact
samples. The interval must be unwrapped and fixed for the entire horizon;
the clock and semi-implicit update must match. A wrapped angle, changed
coordinate/owner, time-varying interval/slew, stale rate, inferred missing
state, uncertain boundary or different integration law does not supply
this proof. In those cases call the unchanged exact evaluator. A candidate
that changes the future interval or horizon needs a new certificate.

The certificate never marks pass. It can only produce a strict rejection
witness or request exact evaluation. It does not claim that an inconclusive
candidate will choose a viable control or stop. It does not waive testing
the other side of the angle range.

## Independent validation and local results

The separate exact evaluator integrates the actual rate update step by
step with constant, alternating and brake-then-target synthetic controls.
It independently records min/max angle over the *whole* horizon, including
the initial state, and classifies pass/reject/numerical unknown. It does
not call the closed form. The deterministic rows count a false rejection
against any reference pass OR unknown, and false pass against any reference
reject OR unknown. Both and any other class disagreement are hard failures.

Independent tests compare closed form with explicitly repeated zero-target
integration over 3,000 cases (positive/zero slew, varied period/horizon,
integer ties and nearby values); 1,800 arbitrary explicit feasible
angular-rate sequences establish additional non-rejected witnesses.
They test sign reflection, change of zero angle, short horizon, zero rate,
no slew, nonfinite and missing premises, and boundary uncertainty.

The task has 20 independent training plus 20 holdout seeds, each 13
recipes including immediate versus later inevitable overshoot, shortened
horizon, near-limit and integer stopping boundaries, nonbraking feasible
or failing candidate controls, zero-slew, stale/unknown premise and initial
angle violation. There are 520 artificial conditions. Both profiles leave
the exact classification intact (holdout 80 passes, 160 rejects,
20 unknowns).

| 260 held-out conditions | Exact-only | First-step witness | Full finite-horizon witness |
|---|---:|---:|---:|
| Exact evaluator calls | 260 | 220 | 160 |
| Exact sampled angular ticks | 22,735 | 19,102 | 13,201 |
| False reject / false pass | 0/0 | 0/0 | 0/0 |
| Classification mismatches | 0 | 0 | 0 |
| Scalar pipeline median wall time, ms (local) | .213 | .185 | .139 |

Full finite-horizon proof avoids 100/260 exact calls (38.46%) and
9,534/22,735 exact sampled ticks (41.94%). Of the 160 true rejects, 60
still go to exact. All passes and unknowns still go to exact. The
incorrect continuous-distance diagnostic would reject 40 held-out
reference passes or unknowns (20 passes, 20 unknowns); it is NOT an eligible profile or part
of the production pipeline.

Timing is informational: Node 24.24.0, 7 alternated batches of 2,000
traversals after 200 warm-up traversals per mode; median per traversal.
The tiny scalar loop is sensitive to machine/scheduling conditions;
shorter measurements were substantially variable. Avoided calls/ticks
are deterministic, timing is neither a worker eligibility criterion nor
evidence of actual game-speed improvement. The worker independently
re-evaluates exact oracle conditions even when they would be avoided in
the actual candidate pipeline; these oracle calls are not counted as
avoided pipeline work. Loss is exact-call fraction, not a mixed-work
budget.

## Integration checklist (not integrated)

Use the actual same-owner sampled angle/rate at admission and the exact
fixed per-tick slew/angle-range/horizon already required by the expensive
evaluator, with the same discrete update and sign convention. Reject just
the candidate with a certified strict overshoot; do not change rate, angle,
support state, physics caps, success criteria or next-action result. On
inconclusive/unknown call exact. Compare original vs screened candidate
identities, first actual violations, all guard classifications, exact
calls/ticks, final physics evidence and end-to-end runtime. Never use
synthetic limits or synthetic savings as game or biological results.

```sh
node --test pitchlab-worker/angular-braking-distance.test.cjs
node pitchlab-worker/angular-braking-distance-benchmark.cjs
node pitchlab-worker/run.cjs
```
