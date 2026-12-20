# Synthetic terminal landing necessary-condition geometry

This is a publicly reproducible, entirely artificial instantaneous geometry test. It is **not** the complete motion controller, evidence of human feasibility, acquired ground support, recovery, ball contact force, ball prediction, anatomical dimensions, or whole-body collision. The fixtures use constructed synthetic geometry and units. A clear result only means the explicit terminal guards under the declared assumptions are clear. A rejected result rejects that specified endpoint in this model, not every movement to the goal. Unknown must fall through to a fuller analysis or be treated as unresolved; it cannot be promoted to clear.

This task is distinct from existing touchdown-pivot-rate (discrete orientation rate/ground pivot), discrete-PVA (sampled point motion and cuboid/sphere trajectory checks), contact-normal-frontier (fixed ellipse impulse and recovery), and COM/joint reachability (reachable root and joint-length constraints). Here two terminal feet are each an explicit finite union of full-dimensional oriented rectangular convex solids (OBBs). The independent problem is simultaneous geometric nonoverlap, known sole normal/plane, and nonoverlap with a given bounded arrival-ball center region. No intermediate path or rate is evaluated.

## Premises

- Known synchronized terminal poses of both rigid piece unions; each piece has a center, three orthonormal axes (including mirrored frames), and strictly positive half extents. A supplied shape not representable by these pieces, unknown pose/contact time, or invalid basis is unknown.
- The designated landing sole is face local negative Z of one supplied piece; inward face normal is its positive Z axis. A known planar ground surface, required full-face contact endpoint, explicit normal cosine threshold, and explicit floor distance band are inputs. This is **not** a rigid terrain solver. Full-face contact is assumed requested; a toe/heel-only pivot or unsupported earlier phase is outside this contract. Both feet's piece extrema must respect the declared ground band; the band is a model tolerance, not proof of literally zero interpenetration in a live solver. Near a band/angle boundary the result is unknown.
- A sphere with known radius r has its center in a supplied closed ball of radius u around c at the same terminal instant. The set is a known positional uncertainty bound, not an inferred reachable set. The sphere and foot pieces are rigid for this test. Missing arrival premises are unknown.
- Strictly separated foot volumes required at this endpoint; exact tangency or numerical ambiguity is unknown, rather than accepted as nonoverlap. No identification of technique, target motor action, body state, or outcome.

## Tests and proofs

For one OBB P, the minimum distance from center c to P is d. If c is outside, the largest distance over the uncertainty ball is d+u: distance to a convex set is 1-Lipschitz, and moving along the outward closest-point normal realizes this value. If c is inside, the largest contained centered sphere has radius delta, equal to its nearest face clearance, and the maximum distance is max(0,u-delta), achieved by leaving through that face. The minimum over the center region is max(0,d-u), attained toward the nearest point. Thus reject when maximum distance is strictly less than ball radius by margin; **every** admissible arrival center penetrates that piece. Clear for one piece requires minimum distance strictly greater than r plus margin. All other cases are unknown. If one union piece gives a rejection the endpoint is rejected; if each piece is clear the arrival guard is clear. This is conservative for uncertain arrival regions collectively covered by multiple pieces but by no single piece: unknown, not falsely clear and not an exhaustive coverage oracle.

Each OBB pair uses the separating axis theorem: the three axes of each box and their nine edge-direction cross products. Nonparallel axes are normalized; strictly positive maximum projection gap proves separation, strictly negative gap on every relevant axis proves interior overlap. Exactly parallel redundant axes are skipped. Uncertain nonzero cross products of norm below 1e-6 are deliberately not normalized to prove penetration (conservative cancellation margin); an independent interior witness (inscribed spheres overlapping strictly or one solid's center strictly inside the other) can establish overlap despite uncertain axis. Boundary or uncertain results remain unknown. Check every inter-foot cross-piece pair unless a strict earlier rejection with the same canonical priority is established. Analytic projected radius equals the sum of three half extents times absolute dot products and matches the exhaustive eight-corner extrema. Axis-aligned bounding interval disjointness is also a sufficient separation witness. All floor, ball, and inter-foot outcomes preserve canonical rejection priority; unknown premises fail closed.

The benchmark uses the exhaustive same-formula corner projection mode 0, status/reason parity and independent test cases. The independent unit-test oracles check 650 generated full-dimensional rotated OBB pairs by intersecting 12 halfspaces: enumerate feasible vertices by triple-plane intersections, inspect strict interior of their centroid, and abstain at degeneracy. For 500 ball regions a separate triangle-face/edge distance implementation, exact constructive extremal center directions and additional sampled directions test the analytic distance interval. Other unit tests cover floor-plane/angle boundaries, point tangency, tiny overlap vs gap, invalid/unknown geometry, finite unions, both feet, strict priority, rigid transformations and reflections. These independent tests are separate from every benchmark view; no claim of independent oracle evaluation on all 1,920 views.

## Candidate comparisons and compute

Each profile uses 48 distinct training and 32 independently seeded holdout fixtures, 24 views each. Holdout uses three pieces per foot instead of two, independent seeds and varied orientation/aspect ratios; intentional unknown and overlap cases retained. All five profiles agree on all 1,920 fixture-view comparisons: 302 clear, 243 arrival-ball rejections, 332 inter-foot rejections, 400 floor-pose rejections, 320 mixed/boundary ball unknown, 83 inter-foot unknown, 240 missing-premise unknown. No false rejection, false clear or status/reason mismatch against exhaustive mode 0.

| Mode | Method | Deterministic work proxy | Mean normalized work loss | Search-only median, ms |
|---|---|---:|---:|---:|
|0|all guards, full corner projection SAT|2699094|1.000000|419.12|
|1|canonical early-stop, corner projections|435437|0.171871|141.76|
|2|full guard enumeration, analytic support projections|1188486|0.440144|111.10|
|3|early-stop and analytic support projections|155581|0.062075|40.85|
|4|mode3 plus strict interior and AABB proofs|178928|0.070050|33.98|

Five interleaved warm search-only timing passes on a shared host (Node 24) are separate from the validation time, which also runs mode 0. The deterministic proxy is dot products + corners generated + axes visited + ball tests + foot pairs; it omits some arithmetic and is not FLOPs. The adapter's worker objective is normalized equal-unit work proxy, not time. Mode 3 reduces proxy by 94.2% relative to exhaustive mode 0 and 64.3% relative to early-stop corner mode 1. Mode 4 performs more counted work than mode 3 but lower local median time. This is an artificial stress mix and cannot predict runtime or success rates in the actual game. All 4 candidate modes eligible locally; mode 3 best by training/holdout work loss .071268/.048286. No production adoption or completed improvement loop is credited.

## Reproduce

```sh
node --test pitchlab-worker/terminal-landing-geometry.test.cjs
node pitchlab-worker/terminal-landing-geometry-benchmark.cjs
node pitchlab-worker/run.cjs
```

The benchmark reads the matching task from the active or archived queue. Link production use only after verifying piece geometry, terminal timing, sole normal/ground semantics, arrival bound, and tolerance correspondence. It must not replace subsequent continuous movement, actual shared-ball dynamics, force/contact or recovery checks.
