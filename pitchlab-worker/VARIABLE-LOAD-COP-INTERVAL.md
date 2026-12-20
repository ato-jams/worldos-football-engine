# Synthetic variable normal-load share interval for a prescribed CoP

This is public artificial engineering geometry. It extends the previous fixed-load projection problem in a **different** direction: load share is a variable, but the requested pressure center and total normal load are fixed. No game source, private traces, human observations, human GRF, clinical limits, motion planner, joint dynamics, or actual body support claims.

## Contract and proof

Two fixed coplanar convex pressure patches P1,P2 are expressed in a common planar frame for the same contact sample. Known normal total N > 0, individual normal load caps C1,C2, known previous fraction a0, maximum change rate s in *fraction per second*, elapsed dt, and lower/upper allowed fractions L0,U0. Each foot's nonnegative normal load is N1=aN, N2=(1-a)N. The allowable scalar interval due to loads alone is

```text
L = max(0, L0, a0 - s*dt, 1-C2/N)
U = min(1, U0, a0 + s*dt, C1/N)
```

If bounds are clearly disjoint the load problem is empty. A numerical near-crossing is unknown. Known fixed bounds L=U are permitted, including zero or one. The rate is expressly a bound on the fraction (not N/s); if the actual model has a changing total normal force and absolute load-rate bounds, derive the corresponding current fractions from the actual prior forces and that model before using this formulation. Do not silently treat a force rate as a share rate.

For a **prescribed** CoP c, the feasible variable share values satisfy

```text
c ∈ a P1 + (1-a) P2,   L ≤ a ≤ U
H_i(d) = max_{p_i ∈ P_i} d·p_i
d·c ≤ H_2(d) + a (H_1(d)-H_2(d)).
```

For 0<a<1, every facet normal of the convex Minkowski polygon is among the outward unit facet normals of the two patches; at a=0,1 it remains sufficient to include their union (the active patch's full facets are present and the other inequalities are valid). Each such inequality clips a scalar lower/upper bound or is independent of a. Their intersection with [L,U] is exactly the feasible share interval in the idealized geometric model. The requested load fraction a* is a **preference**, not support evidence: the nearest share is its Euclidean projection onto this interval.

Given a feasible a, find c1 ∈ P1, c2 ∈ P2 with c = a c1 + (1-a)c2. This establishes the pressure-resultant and individual normal-force constraints within the model, not an actual human contact. Zero-share unused centers are harmless. Does not establish horizontal force, friction, pressure/shear coupling, yaw/roll/pitch dynamics, load-transition timing beyond the input scalar slew bound, joint torques, legs/reach, recovery, body trajectories, or overall feasible action. If the physical model uses different patches, changing/noncoplanar supports, unknown resultant CoP/normal total, unknown previous load, unknown slew/caps, or other restrictions, leave the original solver/physical constraints in control. No failure in this bounded model proves human impossibility.

## Independent exact reference and candidates

- **Mode 0 reference:** Center geometry at c. Construct the reachable CoP region for the allowed share interval as the convex hull of the **pair-vertex Minkowski cross-sections** at L and U (one slice for L=U). The region is convex: pressure mixture masses are nonnegative fractions with a linear sum constraint and share interval. Every point in this convex hull belongs to some allowed share slice, and every allowed slice is included in it. Use geometric margin for robust empty/unknown/feasible classification.
- For a robust interior target, lift the original vertices to (x,y,a), with a=1 for patch 1 and a=0 for patch 2. Fix x=y=0 in the centered frame. The extrema of a are extrema of a linear objective over convex mixture weights constrained by sum(weights)=1 and x,y equalities. A basic solution has at most three nonzero weights. Enumerate single vertices, segments and all triples with admissible barycentric weights to obtain min/max a. Clip by L,U. Interpolate the two extreme feasible mixtures to recover independent pressure witnesses at the selected share.
- **Mode 1:** expanded support-inequality necessary test only; strictly disjoint even with +4× numerical margin means empty; otherwise reference.
- **Mode 2:** same expanded empty test. If a contracted set (-4× margin) is nonempty, the prescribed target has a strict fixed-slice geometric margin, so clip the unshifted support inequalities to obtain the full feasible interval. Project preference a* to interval, reconstruct pressure witness by a pair-vertex cross-section fan, and check normal and pressure residuals. If ambiguity, tiny denominator, near-crossing, invalid witness or no contracted interval, route to independent reference. The expanded/contracted margin is conservative: if any allowable CoP lies within the tolerance ball, all expanded support inequalities hold at its share; if contracted inequalities hold at some share the tolerance ball is contained in that fixed-share polygon.
- Outputs distinguish `feasible`, `empty`, `unknown`. Tangency/near geometric boundary returns unknown instead of admission; exact fallback may still prove a robust feasible or empty case. No fallback path is accepted as success without classification and witness.
- Bounded finite input model: 3–16 supplied vertices per patch, well-conditioned nondegenerate convex planar regions, centered arithmetic, EPS=1e-8 scaled geometric tolerance and ATOL=1e-9 fraction tolerance. These are numerical engineering tolerances, not human physical tolerances. This is floating-point geometry, not exact arithmetic for all scales/degeneracies.

Counts: deterministic score is the fraction of conditions still using reference or unsupported/unknown path (conservatively counts load invalidity and unknown inputs as a call even if geometry is not run). Count pair vertices, lifted triples, support evaluations (dot products), and inequality visits separately. Reference and witness verification in the evaluation are extra verification work, not an application-time saving. Both algorithms recover and verify pressure witnesses; they need not have identical individual centers.

## Reproduce

```sh
node --test pitchlab-worker/variable-load-cop-interval.test.cjs
node pitchlab-worker/variable-load-cop-interval-benchmark.cjs
QUEUE_FILE="$PWD/pitchlab-worker/queue.json" REPORT_DIR="$PWD/local-results" PITCHLAB_WORKERS=1 node pitchlab-worker/run.cjs
```

Separate 20 training and 20 holdout recipes, each with 20 synthetic conditions: routine feasible, impossible slew, preference below/above feasible interval, impossible caps, fixed previous/zero share/one share, unknown slew and CoP, tangency/near exterior, far exterior, parallel facets, fixed endpoint geometric boundary, constrained caps, near-but-robust inside/outside exact fallback, degenerate patch, exactly fixed cap shares. Varied shapes, orientation, absolute placement, prior fraction, limits and target. No claim of independent real-world distribution; split is separate deterministic seeds with shared construction recipes.

Additional tests independently sample cross-sections over the entire allowed interval and endpoints using pair-vertex polygons, verify closed-form rectangular counterexamples (a ∈ [1/3,2/3]), reconstruct pressure witnesses, generate 240 continuous legitimate CoP mixtures from varied original vertices and separate seeds, compare planar rotation/reflection/translation and physical foot-role swap (a→1-a), and verify unknown inputs/near-boundary exact fallback and task admission/archive.

| metric | Mode 0 | Mode 1 | Mode 2 |
|---|---:|---:|---:|
| training reference/unknown paths | 400 | 360 | 180 |
| holdout reference/unknown paths | 400 | 360 | 180 |
| holdout weighted pair vertices | 16320 | 13120 | 9600 |
| holdout lifted triples | 49336 | 49336 | 1120 |
| holdout support dot products | 0 | 41480 | 41480 |
| holdout inequality visits | 0 | 3111 | 7811 |
| holdout false empty / false feasible / mismatch | 0/0/0 | 0/0/0 | 0/0/0 |

Same holdout classes 200 feasible, 80 empty, 120 unknown; max mode 2 interval endpoint discrepancy 5.76e-16 share, selected preference projection discrepancy 5.00e-16 share, pressure reconstruction residual 8.59e-17m, load violation residual 2.59e-14N (floating-point rounding), per-foot patch violation residual 1.63e-16m. These are numerical artificial comparisons, not measured human values. The mode 2 reference-path reduction is 55%, pair constructions 41.2%, triple enumerations 97.7%; additional support/interval computations are counted.

Informational local Node v24.24.0 median 10.78 / 11.52 / 7.71 **ms per 400-case holdout traversal** for modes 0 / 1 / 2 respectively, warmed up and seven alternating batches x50 traversals. Includes candidate input validation, feasible interval and witness; excludes independent comparison oracle. Runtime depends on machine, sizes and case mix; mode 1 can be slower than reference. Not a claim about game runtime or biological feasibility, not a CI threshold.

## Application mapping (no implementation or adoption here)

This solves variable share for a fixed resultant pressure center and fixed total normal load. Map only an actual contact sample with the real pressure regions, prescribed/physically consistent resultant CoP, total normal load, prior support state, caps and compatible rate bounds. If one of those is subsequently a decision variable, this scalar interval is a conditional subproblem, not an overall feasible set. In a coupled contact wrench problem, maintain the independent friction/moment/pressure-coupling constraints and all existing articulated-body and physical/next-action guards. Never substitute proxy boot geometry, requested load, future contact, or unobserved force for verified state. A candidate interval can reduce search in the compatible subproblem but still requires same-condition game comparison, physical validation and regression before adoption.
