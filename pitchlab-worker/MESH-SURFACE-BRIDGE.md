# Closed column mesh bridge: exact distance work and swept-path premises

## Scope / evidence

This is a **public synthetic** P05–09 numerical adapter. It tests a shape and
clearance contract relevant to rigid-foot models whose closed meshes are
constructed from corresponding flat lower-rim and raised upper-rim vertices.
No private Sites geometry, dimensions, source, run records, UI or human
measurements are included. It does not simulate contact response, support,
load, recovery, dynamics, muscle constraints, or selected action. It is not
a replacement for any game function. The owner must demonstrate the exact
geometry/topology/pose and query semantics of the target version privately,
and compare actual returned closest point (not only distance), contact
normals, branch decisions and traces before adoption.

The existing polynomial/swept-OBB certificate required separately certified
inner and outer boxes. This adapter derives that premise only for a restricted
closed height-graph mesh. It also measures cheaper exact triangle-surface
queries, a different problem from optimizing the box sweep.

## Shape proof

Let bottom v_i=(x_i,y_i,z0) be a strictly convex footprint in cyclic order;
top w_i=(x_i,y_i,z_i), z_i>z0. The input supplies indexed triangles with
exactly the two diagonal-consistent side triangles on each boundary edge,
and bottom/top fans (0,i,i+1). The validator checks paired XY columns,
strictly positive height, constant bottom plane, face multiset including
duplicate/missing faces, and a strict signed half-plane test of every
non-edge vertex against every edge. Face order/winding are irrelevant to
unsigned geometry. Checking local turn signs alone is insufficient to
exclude self-intersection. Convexity and the fan establish a disjoint
interior partition of the footprint, a continuous piecewise-affine roof,
and the side/top/bottom boundary of the closed solid.

The local centre c_xy is the vertex arithmetic mean (inside the convex
footprint), c_z = (z0+min(z_i))/2. A candidate horizontal rectangle centred
at c has halfsizes h_x,h_y; shrink it by s <= min over edges of
(inward signed edge-centre slack minus conservative slack) /
(|edge_y| h_x + |edge_x| h_y). Then all four corners, hence its full
interior, satisfy every footprint half-plane. Its vertical extent lies
strictly between z0 and min(z_i), below every affine roof triangle.
This is an inscribed solid prism. The outer centred AABB includes all
vertices plus conservative slack; affine interpolation and convexity of
the box then include the entire graph solid. Both share the same centre
and local axes, and transform with the same rigid pose.

The validator refuses unsupported/near-degenerate topology rather than
inventing premises. asPolynomialFoot supplies the resulting offset,
outer, inner to polynomial-pose-sweep only for a known fixed
free-pivot or planted-pivot rule. A free-pivot rule is [0,0]; a planted
rule selects the specified pivot by pitch sign. At pitch zero the
two planted transforms agree. Switching between free and planted at
nonzero pitch need not be continuous and cannot be certified by this
contract; unknown if mode continuity is not established. A separate
caller premise is still required for actual synchronized polynomial
execution, no-new-contact interval and simultaneous geometry.

**Boundary is not solid.** A small sphere fully enclosed by a mesh may
have positive boundary distance while intersecting its solid. An inner
solid box may therefore prove solid overlap, never by itself prove a
surface-only contact. A conservative solid clear implies surface clear;
a solid ball rejection in a boundary-only query becomes unknown in
admitPolynomial. Floor and inter-foot constraints in the previous
certificate remain solid/geometric constraints, not surface contact
predictions. Use true triangle-surface distance to reproduce a
boundary-only contract. The exact solid distance is zero for an inside
centre, and boundary distance otherwise. The synthetic implementation
tests fan barycentric height separately.

## Continuous oracle and candidate work

For each synthetic query the foot reference position, yaw and pitch
and the ball centre are linear on a normalized interval [0,1]. Yaw
increments are explicitly unwrapped. The maximum vertex radius about
each pitch pivot bounds pitch rotation; adding that pivot's distance
to the yaw axis bounds yaw rotation. The larger branch radii are valid
across pitch zero. Relative translation and absolute angular changes
yield an upper bound L on distance change. The unsigned boundary or
closed-solid distance is 1-Lipschitz under point displacement and under
the corresponding rigid boundary/solid displacement. Midpoint and
endpoint Lipschitz lower bounds prove strict interval clearance;
strict sampled distance less than prescribed radius plus margin
proves a failure of that query. A positive margin is a clearance
requirement, not a claim of physical collision. Unresolved depth,
unknown mode, or invalid premise stays unknown. Static tangent with
zero motion cannot be resolved by more subdivision, so stop unknown.

Baseline evaluates exact triangle distance on every sample, minimizing
over the entire mesh. All candidates use exactly the same primitive,
lexicographic tie over original face index, same query/premises,
same recursion, same strict thresholds:
- mode 1 visits original-order triangle AABBs; discards only if their
  squared distance lower bound exceeds the best exact squared distance
  with conservative slack.
- mode 2 constructs a deterministic median-split tree, leaf size 2,
  visits near lower bound first, does the same triangle bound checks.
- mode 3 same tree, leaf size 4.

Physical outcome/clear/strict sampled rejection/unknown, witness time,
gap and reason must remain exactly equal to baseline in all registered
queries. Independent tests cover rectangular analytic boundary/solid
distances, mesh validity counterexamples, inscribed corners inside via
ray-crossing polygon oracle, sampled prism contents, independent rigid
transform, direct nearest distance and face-index parity, true strict
witness and sampled clear checks (falsification only). The previous
polynomial certificate is exercised through the derived box; this
does not assert equivalent classifications for solid vs boundary.

Floating-point EPS is engineering slack, not rigorous directed-rounding
interval arithmetic. Scale constraints and near-degenerate refusal
are finite. No claim beyond the stated numeric regime. Exact parity
here means identical outputs for the registered finite cases and
identical distance primitive under conservative pruning; it is not a
complete proof for arbitrary floating-point meshes.

## Reproduce / evaluate

    node --test pitchlab-worker/mesh-surface-bridge.test.cjs
    node pitchlab-worker/mesh-surface-bridge-benchmark.cjs

The registered 48 training and separate 32 holdout records have
independent seed ranges, differing shape vertex counts, roof heights,
face order, pose, ball motion and size. Each record has 12 views:
clear passages, crossing, close vertex, inside centre surface-vs-solid
distinction, tangent/unknown and invalid pivot-mode transition. These
are synthetic, not empirical. The worker loss measures exact
triangle-distance primitive count relative to baseline; it is not CPU
clock or a weighted sum. Box tests, tree nodes/build, solid tests,
sample count, wall time and all verdict mismatches are separately
reported. The benchmark separately measures search-only median wall
time including shape validation/tree build, alternating mode order,
and verifies each result. Official scheduler wall includes baseline/
determinism and report work; never infer speed from distance count alone.
