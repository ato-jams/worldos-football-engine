# Artificial touchdown sole-pivot rate consistency

This test extends the earlier synthetic post-impact sampled history
verification to an actual **following pose and point acceleration** for an
independent rigid sole segment around a horizontal floor pivot. The
existing rotating-point derivative, airborne floor pivot and floor
interval adapters do not compare a stale previous support owner with
the actual consecutive landing pitch samples and resulting next pose.

## Model and oracle

Let theta be the sole pitch. The segment extends from -heel to +toe
in sagittal x. On a horizontal plane, for positive pitch the heel is
the lowest endpoint; negative pitch anchors the toe. A rigid material
point has local coordinates [x, y, z]. Rotation about the anchored
sole endpoint changes both world orientation and reference translation.
If a step crosses zero pitch, rotate about the old endpoint to flat,
then anchor the opposite endpoint at its position at that flat
intermediate state and finish the rotation. No positional reset or
floor penetration is allowed. A yaw angle maps the sagittal plane
into 3D. Sample the 16 internal intervals and check the analytic
model's unchanged fixed anchor, floor clearance and heel-toe length.
For each uninterrupted same-sign segment nonnegative floor clearance
also follows from the sign of sin(theta) and the chosen lowest endpoint.
This is not a general continuous contact/traction or articulated foot model.

Use the same finite angular-rate slew to approach a target rate from
one of three candidate entry rates:
- old support history (counterfactual stale-rate baseline),
- zero reset,
- wrapped consecutive actual airborne-to-landed sample pitch difference / dt.

All profiles use the same landing pose and previous actual airborne
sample, same target rate and slew, same rigid pivot rule, same fixed
sample period, and same material point and guard limit. The independent
reference derives the **following pose** by explicit sagittal origin
displacement about a fixed anchor, adding two translations for an
across-flat step. The candidate computes a generic world-space transform
about the stationary endpoint. The reference does not call that transform.
The following point acceleration is the norm of the actual position
second difference over dt² (not an instantaneous angular acceleration).
A missing, stale, wrong-leg or wrong-owner predecessor is unknown,
not a zero-rate assumption.

The 350 m/s² limit is an engineering test for one synthetic material
point, not a human threshold. A false pass is candidate pass/reference
reject; a false reject is candidate reject/reference pass. Within 1e-6
m/s² of the guard, classify numerical boundary uncertainty; a disagreement
with this third category is counted separately. The underlying reference
can reject even when the corrected history is transferred perfectly.
The baseline is a deliberately partial artificial counterfactual,
not asserted to be the production code.

Six artificial recipes per each of 16 training and 16 independent
holdout seeds cover positive/negative/flat pivot, opposite signs, near
zero crossing, equal old and fresh rate, different angular slew and
independent synthetic near-guard constructions (previous airborne
horizontal offset only; no adjustment to pass a candidate). 192 distinct
rigid pose scenarios. All are generated locally, with no human, archive,
private source, force, material calibration, or gameplay data.

The loss penalizes classification disagreement, normalized max acceleration
residual, next angle error and next absolute point error; it is a diagnostic
score rather than physical energy. Hard guards verify finite values, exact
rigidity, plane clearance, and static pivot anchor. Correct classification
requires zero false passes/rejects/boundary disagreements, regardless of
mere numerical eligibility. Fixtures also test rigid transforms, missing
history and explicit fixed anchor math.

## Local results (96 held-out scenarios)

| Mode | False pass | False reject | Boundary mismatch | Max material point accel residual (m/s²) | Max point error |
|---|---:|---:|---:|---:|---:|
| Stale support rate | 10 | 19 | 4 | 1422.084886 | 6.172 mm |
| Reset rate to zero | 14 | 5 | 4 | 800.885058 | 3.476 mm |
| Use actual samples | 0 | 0 | 0 | 1.03e-10 | 4.45e-16 m |

The corrected profile matches the independent reference's 63 passes,
29 rejects, and 4 numerical boundary unknowns, **not 96 physical passes**.
29 of the corrected following poses cross flat. The worst fixed anchor
drift is below 4.5e-16 m. Zero resetting can reduce an error but increase
another (false passes), and it is not a general correction. The worker
loss score is not a human-feasibility claim or evidence of downstream
game improvement.

Downstream validation must preserve the measured actual landing samples,
ownership boundary, exact full body support/ground collision/ball dynamics
and guards. Check actual following pose and point acceleration over the
same pre/post-tick conditions, then recovery and subsequent action.
No hard guard may be relaxed or marked successful based on this synthetic
point model.

```sh
node --test pitchlab-worker/touchdown-pivot-rate.test.cjs
node pitchlab-worker/run.cjs
```
