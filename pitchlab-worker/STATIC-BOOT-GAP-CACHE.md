# Static boundary gap cache (independent synthetic study)

**P05–09 geometry screening only.** A planted rigid reference shoe whose exact
geometry and pose remain unchanged can retain an *exact* point-to-boundary
distance query at a previously observed centre. Every artificial fixture has
two rotated, scaled cuboid triangular meshes. No game geometry, actual player,
real trajectory, materials, private UI or data are included.

Baseline uses a full boundary triangle scan inside the radius-and-padding
expanded local AABB; outside that domain its gap returns the nonnegative
padding value. At each observation its broad predicate is
`gap - R - eps > 1e-8 m`, with a supplied nonnegative ball-centre excursion
bound R for that tick. The same R and strict margin are used for the candidate.
Unknown is **not** a collision finding and must use any unchanged downstream
solver. This fixture does not derive real ball dynamics or R.

For a fixed nonempty closed triangle set S, exact boundary distance satisfies
`d_S(p) >= d_S(a) - ||p-a||`. If a query returns the padding fallback, the
true distance minus radius is at least padding because every triangle lies
inside the unexpanded AABB. Conversely a *new* query can become a padding
fallback at a corner even where true gap is much larger. Thus with reference
gap g, cache anchor a and pad h:

`g(p) >= min(g(a),h) - ||p-a||`.

The new certificate subtracts an additional bounded-domain numerical safety
margin before the same strict clearance test. If this lower bound cannot pass,
perform the exact reference query. Exact repeated-centre values may be reused
but reapply the *current* R. Scope is fixed pose, fixed geometry and exact key
including origin, yaw, pitch, scale, both AABB corners, shape revision, radius,
padding and cacheable flag. Changes invalidate; uncacheable pose executes
direct query; invalid domain clears cache and remains unknown. No stale
certificate may authorize moving foot geometry. A boundary-only distance does
not distinguish ball fully enclosed by a mesh from a ball outside: this is a
parity experiment, not a full physical collision solver.

Tests use separate seeded 96 training and 72 held-out streams (different
clock/rates, world translation, scales, near margin, inside, closing,
stationary, decaying drift, observation perturbation, transform and pose/
geometry/radius/padding mutation and malformed input). Each stream contains
two independent queries per observation across 620–720 ticks. The distinct
geometry oracle computes the analytical rectangular boundary distance, not
triangle projection. A dedicated corner crossing demonstrates why the cached
anchor must be clipped to pad. Tests check every decision (false clear,
false reject, invalid domain, exact-pose key, changed tube, unknown), guard
lower-bound direction and roundoff residual. Loss = exact reference query
invocations / baseline invocations; separately report triangle evaluations,
expanded-box returns, cache operations and timings. No per-case reference
query increase allowed. This does not prove net performance in a production
integrator nor physical/human feasibility; those require independent
actual-engine trace and regression.
