# Prescribed dynamic-support terminal envelope (synthetic P05/P09)
This independent arithmetic adapter is a **necessary rejection test only**.
It covers prescribed support geometry changes (unload, one-foot support,
proposed landing and load increase) and a positive known normal/height
sequence. It does not assign motion, certify touchdown, or remove the need
for a coupled body/ball simulation, continuous collision/ground checks,
joint/kinematic constraints, load rates, friction/force limits, recovery and
next-contact checks. In particular, a non-rejected plan is **unknown**, not
a successful or admissible plan. It says nothing about all human movements.

## Equation correspondence and premises
For one outer tick the existing model's horizontal CoP-force relation and
constant-acceleration tick update have the form
`a = lambda*(p-u)+d, lambda=N/(m*z)`,
`p' = p + v*dt + .5*a*dt*dt, v' = v + a*dt`.
Here u is a center of pressure, d is horizontal drag acceleration, and N,
m,z are normal force, mass, COM height. Given positive prescribed lambda
and a supplied isotropic drag bound |d| <= dmax, the scalar projection onto
any unit direction n follows the same recurrence. For a fixed landing
height, use terminal capture p+tau*v (tau=sqrt(z_end/g)).
The test uses independently supplied lambda, dt, drag bounds and tau;
**the caller must establish** these premises across the entire proposed
schedule (including actual support polygons, unload/reload bounds, and
vertical trajectory). Guessing a future normal sequence without proving
that it applies only rejects that *conditional* sequence, not all plans.

At each tick the allowed CoP is a mixture of both convex sole point hulls,
with first foot load share in [lo,hi]. lo=hi=0 represents support of the
second foot only; in the current adapter both polygons are supplied even
if one carries zero load. The candidate only changes the way each
direction's min/max are evaluated. With nonnegative weights, the joint
extreme is attained by selecting the extrema of both point sets and one
endpoint of the share interval. The baseline explicitly enumerates the
endpoint pairs and projects each. The candidate projects points once per
direction and evaluates the two weighted intervals. It neither chooses
an arbitrary force nor changes the support or time schedule.

The 2x2 discrete transition on (p,v) has nonnegative entries for each
lambda>0 and dt>0. Thus the lower p and v bounds can be rolled forward
together using the largest projected CoP and the most negative projected
drag; the upper bounds use the smallest CoP and most positive drag. This
is a directional relaxation: per-tick choices may not be jointly realizable
in the body, share history, other directions, or with friction, joint
motion, force limits, continuous contact, or uncertainties. It can never
certify feasibility. At the terminal geometry, if for any exterior face n
the lower projected p or lower projected capture exceeds that face's
margin-adjusted limit, no trajectory obeying the supplied premises can
terminate there. Intermediate instantaneous support capture is intentionally
not demanded by this *terminal necessary check*, and the caller's existing
intermediate physical guards must remain active.

The finite numerical domain is bounded (24 terminal points, 12 per sole,
240 steps, total <=1 s, lambda <=45 /s², dt 1–20 ms); malformed or out-of-scope
inputs are unknown. The strict comparisons contain coordinate/growth-scaled
engineering slack. Cases close to a face threshold recalculate by the
direct pair method. Floating-point JS is not directed rounding or a formal
proof for unbounded input. Regression requires identical ordered rejection
masks between baseline and optimized arithmetic, false rejection and false
unprune zero relative to the direct relaxation, and interval residuals below
engineering tolerance. A separate direct vector sampler checks containment
and rejects no sample that meets the terminal COM/capture conditions. It
does not establish that the sample meets every physical guard. A small
three-step exhaustive vertex/endpoint/drag-extreme control enumeration
independently checks directional extrema, and a static-vs-time-dependent
terminal example checks the scope of the relaxation.

## Comparison
Fixture recipes are independently seeded 16 training and 16 holdout.
Each recipe includes 18 independently generated translated/rotated starting
states, 4 endpoint plans per state, unload/single/reload timing, varying
positive lambda, terminal polygons, load intervals and drag bounds. A few
explicit boundary rows shift only the terminal constraint to test near-face
numerical fallback; these are sensitivity controls, not claimed physically
reachable new supports. Last plan per recipe contains invalid share interval
as fail-closed control. Training and holdout use distinct duration and dt
families, fixed before evaluation. Every valid plan has six fixed-seed
vector trajectories for falsification. These conditions contain no real
human measurements, private source or private trajectory.

Loss is a deterministic arithmetic proxy (6 per pair interpolation,
3 per direction dot, 3 per weighted scalar combination, 12 per lower/upper
propagation), counting actual operations in the two inner methods; it omits
common fixture/validation/face setup and verification overhead. This is not
FLOPs or a gameplay speed claim. Test wall time separately. Compare each
fixture loss and masks/interval containment, with no worsening of any holdout
and at least 1% mean training improvement. No production integration is done.
Run `node --test pitchlab-worker/dynamic-support-terminal-envelope.test.cjs`.
