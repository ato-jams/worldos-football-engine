# Fixed-pressure point-couple matching (synthetic P09 wrench witness)
This bounded numerical candidate comparison uses only artificial planar support
points. It compares the incumbent *span*-greedy disjoint-pair construction
with a direction-specific greedy fallback and a bounded exact maximum-weight
matching fallback. It is not a new drill, a technique selector, or an optimizer
over normal-pressure allocations. No private Sites source, trace, human data or
anatomical threshold is part of this study.

For each foot, take known positive or zero normal loads n_i, planar points
p_i, tangent force t_i, coefficient mu, and requested total yaw moment about
a fixed planar origin. For pair (j,k), use d = perpendicular(p_j-p_k)/length;
equal/opposite tangent increments +lambda*d and -lambda*d conserve net force
per foot; same-plane points preserve roll/pitch moment. Positive and negative
increments must satisfy both exact circular friction cones. Solving the circle
quadratic gives positive and negative capacities; the independent tests instead
use 70-step bisection to test each direction. The maximum signed torque increment
of one pair is length*capacity. Disjoint endpoints permit scaling all pairs
along a convex path to realize an intermediate increment without violating
either circle. The normal and position of every point remain unchanged. A
clamped yaw is an achieved partial wrench, not a successful requested yaw;
if base pressure certification is unavailable, the adapter returns unknown.

Baseline selects pairs by the span (positive+negative torque capacity). Mode 1
retains that result when sufficient for the requested direction, otherwise
tries direction-specific sorting and greedily disjoint edges, retaining whichever
matching better serves this request. Mode 2 also uses a bitmask maximum-weight
matching DP when still insufficient, selecting an exact direction-specific
maximum in the **disjoint-pair** subset for at most 8 points/foot. This is not
a full friction wrench or pressure feasibility proof: overlapping shears, other
load distributions, nonplanar points, full-body angular momentum, unmodeled
ground properties or future motion can yield other solutions. The baseline and
candidate hard guards are the *same*: nonnegative fixed normals, fixed planar
points, net force conservation per foot, true friction circle at every vertex,
achieved (not requested) yaw reconstruction, and no increase in unmet torque
relative to the incumbent. Known unsupported/malformed input is unknown.
A negative requested relative yaw is handled with a signed increment, not an
absolute value.

Loss: mean magnitude of unmet requested yaw over supported inputs (Nm).
Separate costs: evaluated point pairs, rank comparisons, visited edges, DP
states/transitions and total work proxy; no claim of production runtime. Tests
include brute-force matching plus independent cap bisection, positive/negative
targets, exact baseline witness when already sufficient, rigid transform,
reflection, foot exchange, and malformed/unsupported input. Training uses
eight-point artificial sole patches, holdout independently sampled 4–8-point
patches, independently seeded positions and directions. Both use uniform net
shear ratio per foot; an additional independent test permits differing per-point
shears. No empirical calibration. Any Sites use requires separate matched
source/conditions, integrated achieved torque and pressure witness regression,
real body/pelvis/foot constraints, and computational budget evaluation.
