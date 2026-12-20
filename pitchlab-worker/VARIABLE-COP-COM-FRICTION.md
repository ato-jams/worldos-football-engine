# Synthetic variable-share pressure region + next COM/capture + friction projection

Public artificial one-sample subproblem. No private engine, state/trace, motion archive, real GRF, body/joint model, or biological calibration. Builds on the independently tested weighted-CoP force projection and variable normal-share interval, but adds **simultaneous one-tick kinematic inequalities before the CoP projection**. It does not count the earlier tests as a new improvement.

## Exact bounded contract

Required: two known fixed coplanar convex pressure regions, known total positive normal force N, known prior normal fraction, caps, valid fraction-slew interval and its actual elapsed time, prescribed roll/pitch moment M about the known COM reference p at height h, known mass m and current COM p,v, known constant horizontal acceleration offset d (e.g. drag under this toy model), fixed next tick dt, fixed capture rate omega > 0, known next-COM and capture halfplanes (same frame/sample), **common** known isotropic friction coefficient mu for both feet, independent pressure/shear resultants, and no coupled yaw constraint.

The two feet may have different normal loads but must have the **same** mu under this contract. With unequal coefficients, the aggregate friction radius depends on share a; the planar disk and CoP interval are then coupled via a. Do not apply this decoupled formulation to that case. Unknown flags return unknown, not success. A known prior share with its elapsed slew time is not a prediction or arbitrary future weight; if absolute normal-force rate is used in the actual model, derive the correct fraction interval with the true prior and current total load. Next integration dt is separately specified; the synthetic fixtures set both elapsed times equal.

Let [L,U] be the allowed load-fraction interval from the previous public task. For a in [L,U], normal forces are aN,(1-a)N. The aggregate pressure region B is convex hull of the pair-weighted Minkowski slices at L and U, by convex mixture weights with the single linear interval constraint. Define origin o = p + (-My,Mx)/N and local pressure center x = CoP - o. The moment constraint gives

```text
F = -(N/h) x
friction: |F| <= mu N  ⇔  |x| <= h mu
acc = d + F/m = d - k x ; k=N/(m h)
next COM p' = p + v dt + 0.5 d dt² - 0.5 k dt² x
next v'     = v + d dt - k dt x
capture c'  = p' + v'/omega
```

This next-state relation is specific to constant within-tick acceleration and trapezoidal position integration, not a generic integrator or assumed measured human response. Write each actual halfplane as unit n·(p' - anchor)<=0 (or c' for capture). For the corresponding affine base b0 and positive scalar coefficient t, this becomes (-n)·x <= n·(anchor-b0)/t. Let K be the intersection of all converted halfplanes. The feasible local pressure-center set in this toy model is B ∩ K ∩ disk(0,h mu). Choose the Euclidean nearest CoP to a requested CoP – not a discrete technique label or forced ball state. Then independently find the compatible share interval for that specific CoP, project a load preference onto it, and reconstruct the two pressure centers. For common mu, shear witness Fi=ai F obeys each friction disk and reconstructs F. Direct forward verification recomputes actual acceleration, p', v', capture, original halfplanes, normal caps/slew, pressure and friction/moment relations.

No joint torque, ankle load, angular acceleration, torsion, coupled pressure/shear, contact transition, variable terrain plane, body reach, swing execution, whole-body feasibility or human realism follows. Do not replace original guards with this subproblem. Model mismatch/unknown means preserve actual solver. Missing/invalid bounds, malformed/degenerate geometry or unsupported premise are unknown (except definitively disjoint known normal bounds); tangent/near-boundary geometry may be unknown. Numerical tolerance EPS=1e-8 scaled in centered geometry; ATOL=1e-9 fraction. Not arbitrary-precision generality.

## Reference and candidates

- **0 independent full region:** all endpoint pair vertices → convex hull. Clip full polygon by each converted halfplane. Expanded/contracted clipping with numerical margin separates certainly empty, robust nonempty and unknown. For nonempty polygon ∩ disk, enumerate nearest points on each clipped edge segment plus disk projection and interior request; verify projected point. Compute the share interval by original lifted LP single/segment/triangle pressure mixtures, reconstruct witness, and directly verify the original equations. Projected CoP on a pressure boundary may use a verified lifted witness; numerically unresolved boundary is unknown. Coincident/tangent feasible-set rank losses other than known zero-friction origin intentionally remain unknown.
- **1 cheap necessary rejection:** support B(d) is max of the weighted patch supports at the two allowed fraction endpoints. If a single converted halfplane excludes all of B or all of the disk, or a sampled support direction separates B and disk, the full intersection is empty (strict scaled margin). These checks are not complete; coupled contradiction goes to full oracle.
- **2 strict early identity:** mode 1 plus accept the desired CoP unchanged only if strictly in disk and every converted halfplane and the previously tested variable-share support solver returns a strict feasible interval with checked pressure witness without its reference path. The point is itself nearest. Otherwise full reference.
- **3 merged endpoint projection:** mode 2 plus previously verified convex edge merge for the two endpoint Minkowski slices, rather than enumerating all weighted pairs. Clip the merged region and perform the same exact disk-boundary projection. It still performs projection/clip work, not an identity shortcut. Find share interval using the prior support solver for robust interior, or independently lifted interval for pressure-boundary solutions. Verify full pressure, force, moment, next p/v/capture in the original frame. Unknown or requested numerical-boundary status falls back to the pair-hull reference. Cheap tangent certificates and request near a plane/disk boundary bypass the merged attempt, avoiding redundant clipping. Counts include attempted candidate work before fallback.
- Output set status nonempty/empty/unknown, requested status pass/reject/unknown, projected pressure point/share interval/selected share/witness. Nonempty with rejected request is not achievement of that request; unknown is not admitted. Projection is a planned feasible value within a bounded model, not an observed support contact.

Independent full reference uses a different endpoint construction and lifted interval solver than shortcut mode 3. Shared convex clipping/projection is additionally tested against an analytic both-active disk/halfplane solution and direct feasible pressure mixtures with the projection variational inequality. Prior public reference components are reused unchanged; no external AI/API.

## Reproduce

```sh
node --test pitchlab-worker/variable-cop-com-friction.test.cjs
node pitchlab-worker/variable-cop-com-friction-benchmark.cjs
QUEUE_FILE="$PWD/pitchlab-worker/queue.json" REPORT_DIR="$PWD/local-results" PITCHLAB_WORKERS=1 node pitchlab-worker/run.cjs
```

20 training, 20 different holdout seed recipes, each with 20 views (400 conditions per split): interior request, disk-only projection, pressure-only projection, next-COM boundary, capture boundary, disk and halfplane active, unknown common mu/capture, pressure/disk disjoint, halfplane/pressure disjoint, halfplane/disk disjoint, tangency, fixed share, requested boundary, unknown prior share, coupled disk/planes disjoint, zero friction, cap-constrained shares, pressure facet tangency, near requested boundary. Vary patches, states, total loads, moments, orientation and translation. Shared synthetic recipe family, not an independently measured distribution. Seven tests also use closed-form intersection x=(.08,.06), independent direct forward and variational-inequality checks of feasible original pressure mixtures, planar rigid transformations/mirrors (moment axial), swapped physical foot roles, 200 independently seeded continuous targets and regions, unknown/boundary fallback, queue/archive identity.

Deterministic score: count of **full pair-hull oracle or unsupported/unknown paths**, not all exact calculations. Counts conservatively charge unknown premise as one oracle path despite early validation exit. The edge-merge pipeline still does clipping/projection and may run share LP; report those separately along with additional edge/support work. The comparison oracle in verification is not a saving in the actual application.

| holdout count | 0 | 1 | 2 | 3 |
|---|---:|---:|---:|---:|
| full pair-hull/unknown paths | 400 | 340 | 280 | 140 |
| pair vertices (including share witness) | 22340 | 18140 | 16740 | 10440 |
| merged edges | 0 | 0 | 0 | 3360 |
| lifted triples | 50820 | 50820 | 36960 | 13860 |
| exact share paths | 220 | 220 | 160 | 60 |
| support evaluations | 0 | 15671 | 27351 | 41951 |
| polygon plane visits | 6598 | 6038 | 6038 | 6038 |
| projection-boundary candidates | 2705 | 2705 | 1785 | 1785 |
| false empty/reject, false nonempty/pass, any mismatch | 0/0/0 | 0/0/0 | 0/0/0 | 0/0/0 |

Mode 3 holdout full pair-hull path reduction 65%, pair constructions 53.3%, lifted triple enumeration 72.7%, exact share paths 72.7%; plane visits 6598→6038 after tangent/boundary bypass. Added support/edge work is separately counted. Same classes: 220 nonempty, 80 empty, 100 unknown; requests 80 pass, 200 reject, 120 unknown. Max projected point error 1.01e-16 m, max share interval/selected discrepancy 9.03e-15 fraction. Direct witness max pressure residual 1.91e-15 m, normal-load violation 0 N, per-foot patch violation 2.51e-14 m, friction residual 7.11e-14 N, original next-region violation 4.05e-16 m, roll/pitch moment residual 1.33e-13 N·m. These are artificial numerical values, not measured human movement.

Informational local Node v24.24.0 timing, warmed up then seven alternated batches ×30 traversals of the fixed 400-case holdout: median **25.55 / 24.67 / 23.19 / 24.57 ms** for modes 0 / 1 / 2 / 3. These counts include candidate validation, projection and witnesses, exclude comparison oracle. Variability was substantial under concurrent load (mode 0 23.62–47.60 ms; mode 3 22.02–39.27 ms). Mode 2 was fastest by median, mode 3 reduced deterministic structural work most but was slower by median than mode 2. The count-based worker selection is therefore not a timing or adoption recommendation. No demonstrated robust wall-time gain from mode 3 or game speed claim; remeasure representative application distributions and compare both modes. No timing claim is a CI threshold.

## Integration boundary

If the actual code uses endpoint share pressure geometry and exactly the same physical CoP/force transform, common friction, one-tick integration and fixed capture rate, use the test as an independent check on a conditional optimization subproblem. If the model uses variable total normal force, unequal friction, yaw, contact shape mismatch, other integrator or capture formula, changing support/height or additional force restrictions, derive a valid coupled formulation rather than relaxing actual constraints. A valid projected CoP does not justify setting the simulated state to it; it only supplies a prospective physically constrained motion-plan input subject to the existing live solver. Measure real actual-state proposal/acceptance, guards and end-to-end runtime and regression before adopting. No deployment or actual game movement improvement is claimed.
