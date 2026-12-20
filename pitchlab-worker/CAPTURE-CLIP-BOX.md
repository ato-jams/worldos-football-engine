# Exact all-pass short-circuit for affine planar support/capture clipping

This is an independently written public synthetic numerical optimization, not production controller source, private geometry, human measurements, or motion synthesis. It addresses repeated half-plane clips during a finite support-wrench projection, not the feasibility of a future motion. In particular, it does **not** validate a stale trajectory after an external observation or a reference retiming. Replanning, actual body/ball integration and all original guards remain necessary.

## Bounded problem

Two convex, fixed coplanar pressure polygons in the same sample, an allowed normal-load fraction interval, known positive height, positive total normal force, mass, finite horizontal position/velocity/drag, finite step and end-of-step capture time constant. The allowable weighted pressure polygon carries a third coordinate for normal share. For each actual contact hull edge (a,b) with Δ=b-a), a proposed horizontal CoP (c) is checked against two support halfplanes after the same finite acceleration update:

```text
Q(c;k,h) = p + v*h + k*((p-c)*N/z + drag)/m
k_pos = dt^2/2;          h_pos = dt
k_cap = dt^2/2 + tau*dt; h_cap = dt + tau
phi(c) = dx*(Q_y-a_y) - dy*(Q_x-a_x) - margin*norm(b-a)
```

Here tau is computed from the actual supplied next vertical height equation; the position/capture clipping of the weighted polygon is identical between profiles. The eventual CoP/request is projected against the clipped polygon and the original force-cap disk, including carried share reconstruction. The fixture is not a complete contact-wrench or joint/body solver. The numerical guard includes direct forward position/capture reconstruction, force cap, share interval, and projected Minkowski halfplanes; unknown or empty is never a passing witness. The oracle is the reference full sequence of clips, followed by the same projection, and an independently evaluated witness check.

## Candidate

For a finite valid convex polygon P, form its actual coordinate-wise bounds (including all rounded vertices of the latest partial polygon). The function phi is decreasing in c_y for dx>=0 and increasing in c_x for dy>=0 because N/z/m and k are positive. Therefore, the worst bounding-box corner is

```text
corner_x = dy>=0 ? xmin : xmax
corner_y = dx>=0 ? ymax : ymin
```

Evaluate exactly the same scalar function at that corner, including its original arithmetic order. If finite and strictly above conservative numerical slack EPS*(1+max(abs box coordinates,edge deltas)), every represented vertex is on the accepted side. Monotonicity of each finite positive multiplication/division and addition/subtraction also preserves the order in the bounded floating-point domain used here; this implementation avoids a separately rounded large affine threshold. An all-pass reference clip returns the same ordered vertex references; skipping it changes neither the polygon nor its load attributes. If ambiguous or nonfinite, execute the original clip. Invalidate cached bounds after **every** actual clip; rebuild from the actual rounded vertices before the next check rather than presuming interpolated coordinates stay inside an earlier box. The fixture is bounded (coordinates <=16m, dt=.001–.02s, finite nonnegative margins and positive masses/heights/loads), not a rigorous directed-rounding theorem at arbitrary scales.

The shadow audit independently verifies every skipped original vertex, and compares the complete result (ordered weighted vertices, state, selected exact CoP, normal share, horizontal force) against Mode 0 using recursive Object.is equality, including signed zeros. Direct independent witness check uses forward integration and each individual support function. This remains a **no-result-change** acceleration, not a relaxed force/capture guard, and no short-circuit may be used if the expression/constraints differ. In an executing controller all relevant current-state dependencies must be checked; an unchanged previous reference stamp does not certify a new physical state.

## Fixed recipes and results

56 synthetic training recipes ×96 samples, 48 separate holdout recipes with distinct clocks, ranges, seed sets and sample counts. Rotated/translated pressure polygons (4–7 vertices), varying load fraction, COM velocity, normal load, height, drag, force-cap disk, variable margin, interior/active/empty constraints, near-edge cases, malformed inputs. They are different deterministic artificial recipes, not empirical holdout.

| Metric | Training baseline -> candidate | Holdout baseline -> candidate |
|---|---:|---:|
| Conditions | 5376 -> 5376 | 5201 -> 5201 |
| Witness / unknown (unchanged) | 3586 / 1790 | 3528 / 1673 |
| Full clip calls | 64,218 -> 2,487 | 62,662 -> 2,412 |
| Exact clip vertex evaluations | 802,102 -> 32,103 | 782,118 -> 31,228 |
| Additional worst-corner evaluations | 0 -> 64,218 | 0 -> 62,662 |
| Additional coordinate-box vertex scans | 0 -> 75,652 | 0 -> 73,806 |
| Interpolated crossings (unchanged) | 1,504 | 1,518 |
| Projection candidates (unchanged) | 33,845 | 32,732 |
| Wrong skip / full result mismatch / false pass / false reject / independent guard error | 0 / 0 / 0 / 0 / 0 | 0 / 0 / 0 / 0 / 0 |

Loss is (exact clip vertex evaluations + worst-corner function evaluations) / baseline clip vertex evaluations. Coordinate scans, projection candidate visits, and independent audit are separately accounted. Five alternating local passes without shadow verification report median 251 -> 154 ms (training), 248 -> 147 ms (holdout), approximate independent synthetic solve only. Runtime numbers are not CI thresholds and do not imply production speedup. Both algorithms include the same pressure hull, cap projection and result checks; the worker also performs the independent oracle comparison. No production adoption or full-body/human feasibility claim.

Run:
```sh
node --test pitchlab-worker/capture-clip-box.test.cjs
node pitchlab-worker/run.cjs
```

The approved worker task's immutable fixtures reproduce the same clip, corner, skip, geometric result and independent guard counts. The test file also includes an exactly interior analytical rectangle case, active/empty velocity sweep, invalid input fail-closed, rigid-coordinate recipe variation, exact parity and repeat/order independence.
