# Polynomial pose-to-sweep envelope (synthetic P05–09 geometry)

## Scope and non-duplication

This adapter supplies continuous interpolation **bounds** which the already
public [continuous swept-path adapter](CONTINUOUS-SWEPT-PATH-GEOMETRY.md)
requires as inputs. The earlier adapter starts with certified uniform position
and orientation errors about linear centers and fixed orientations. The present
adapter derives those errors for explicit polynomial motions with rotating rigid
finite pieces. The discrete PVA prefilter checks sample positions, the terminal
landing adapter checks one instant, and the planar fixed-orientation contact
frontier uses different geometry; none of these derives the 3D pivot/yaw/pitch
bounds used here.

The problem is a synthetic no-new-ball-contact geometry guard for a proposed
braking/retreat/reposition path, not a successful football action. All shapes,
polynomials, seeds, and tolerances here are artificial. There is no private
source, player data, human physical limit, proprietary geometry, or game UI.
This adapter proves nothing about a player's ability to realize the commanded
polynomial, friction, force, reach, load transfer, recovery, or decision quality.

## Mathematical contract and derivation

Time is synchronized and normalized to `u in [0,1]`. Inputs are explicit
power-basis polynomials for the reference position of each foot, its **unwrapped**
yaw and pitch, and the ball center. Degrees are at most 14; a subsequent
solver/controller must not silently alter the paths or use an incompatible
interpolation. Piece geometry is a certified outer box and optionally a
certified inner box, with the same fixed local orientation and center offset.
The axes are `Rz(yaw) Ry(-pitch)` with ordinary yaw and pitch
conventions; x forward and z up. A piece-center
offset `x` maps to
```
F(u,x) = p(u) + Rz(yaw(u)) [a(pitch(u)) + Ry(-pitch(u)) (x-a(pitch(u)))]
```
where each of the two pitch signs uses a supplied local x-axis pivot `a`.
Zero pivots give an unconstrained translating rigid body. Pivots cannot switch
for an unrelated reason inside an interval. The two sign branches meet
continuously at pitch zero since `Ry(0)=I`. Within each smooth branch, the
partial derivative bounds are
```
R_pitch = max(||x-a_plus||, ||x-a_minus||)
R_yaw   = max(||a_plus||+||x-a_plus||, ||a_minus||+||x-a_minus||)
```
The difference between offsets at any two angle pairs is bounded by
`R_yaw * |deltaYaw| + R_pitch * |deltaPitch|`: hold pitch fixed while
changing yaw, then hold yaw fixed while varying pitch and split that movement
at zero if necessary. This bound does not assume angle monotonicity or a
constant rotational velocity.

For common degree `n`, a power polynomial `p(u) = sum_i c_i u^i` has
Bernstein controls `b_k = sum_{i<=k} c_i C(k,i)/C(n,i)`.
de Casteljau half subdivision gives the exact same polynomial restricted to
each subinterval. Convert all synchronized components to the same degree.
For a vector polynomial `p`, the Bernstein controls of the deviation from
the chord joining its endpoints are
```
r_k = b_k - ((1-k/n) b_0 + (k/n) b_n).
```
Convexity of the Euclidean norm yields the upper bound `max norm(r_k)`
for the entire interval, including unsampled interior positions. Likewise
the minimum and maximum scalar Bernstein controls bound the whole angular
range; these are not estimated from velocity samples. For a rotating center's
offset curve, add the entire yaw width times `R_yaw` plus entire pitch width
times `R_pitch` to the reference-position chord-error bound. This follows
from writing its deviation from its endpoint chord as the convex combination
of its differences from each endpoint. The nominal piece center is the chord
of its actual transformed endpoints, not a new imposed position.

For fixed nominal axes choose the angles at the interval midpoint. Geodesic
orientation deviation is at most the sum of maximal yaw and pitch deviations
from those midpoint angles, by rotation composition. Clamp this upper bound to
pi. The existing swept adapter then uses the additional point movement bound
`2 * norm(outerHalfExtents) * sin(angleBound / 2)`. Ball center uses its
own polynomial chord bound. Thus the shared geometry solver receives a
certified outer/inner envelope across the entire interval. It can prove clear
or reject only via its synchronized finite-piece continuous tests. A rejection
includes a normalized-time strict witness. The actual shape is not displaced.

The floor check is a prescribed numerical penetration band, not support or
normal load. An exact tangent or a mixed inner/outer overlap is inconclusive,
not a forbidden contact or a successful clearance. Geometry claims require
the entire outer bound to clear, or a strict inner witness. Ball is tested as
a finite solid sphere against certified solid shapes, not merely a signed
distance to the rendered exterior surface. A mesh adapter must prove solid
coverage (watertightness and inner/outer set relation) separately; a closest
surface distance from a point inside a closed mesh is not by itself a valid
solid clearance certificate.

## Numerical assumptions and three outcomes

The caller must affirm all four explicit premises:
- executed centers/angles follow the provided polynomial over the whole
  normalized time, not merely at selected endpoints;
- complete synchronized coverage, finite piece geometry with certified
  inner/outer bounds, and no permitted new ball contact;
- constant foot piece geometry and sign-selected pivots throughout; and
- compatible ground plane, ball radius, orientation constraints and bounds.

Missing premises, nonfinite values, unsupported polynomial degree,
pitch-envelope beyond the admitted range, excessive transform bounds,
missing inner witness, or geometric ambiguity produce **unknown** unless
another interval proves strict rejection. Floating evaluation uses
engineering tolerances, not an IEEE directed-rounding formal certificate.
The supported coefficient/range limits are artificial numerical conditions.
For extremely large scale, conditioning, cancellation or a different
geometry, independently verify the residual bound and enlarge outward error
or fall through without a claim. The polynomial conversion and bounds have
no authority over a runtime that actually uses discrete projections,
clamps, collision corrections, nonlinear blending, or an unknown ball path.
A different piecewise polynomial, trigonometric lift or another known
continuous curve must be enveloped and covered explicitly, not substituted
with its sample points.

For transfer to a real candidate whose execution is a foot pivot plus yaw and
pitch, the intended continuous curve and the actually executed path must be
kept distinct. Certify center/orientation errors for every execution interval,
include permitted-contact boundaries and the actual other foot and ball path,
and validate mesh inner/outer geometry without using visual similarity. The
sweep must not certify any trajectory beyond those premises.

## Worker comparison

Four profiles compare the same synthetic geometry:
- 0: uniform leaf partition, unoptimized already-public geometry;
- 1: uniform partition with early termination after a certified rejection;
- 2: profile 1 plus prior adapter's parity-checked fast geometry;
- 3: hierarchical Bernstein interval subdivision, retaining only certified
  coarse intervals and refining unknown ones, bounded by the same leaf depth.

Profiles 1 and 2 retain uniform partition classification. Profile 3 is also
sound under the above premises but might certify extra intervals, since coarse
versus fine envelopes differ; the worker deliberately requires exact
registered-fixture **kind** parity with 0 and counts every difference against
eligibility, including unknown/known differences. Reasons and witness time can
differ but must be actual valid strict violations. Work proxy counts basis
conversion terms, de Casteljau blends, envelope control inspections,
pose evaluations, geometry calls and prior adapter's primitive proxy; it
is heterogeneous, so run separate wall timing and do not call it real FLOPs.

The task contains 48 training and 32 independently seeded holdout records.
Each expands into 12 synthetic views; holdout uses higher-degree bump
polynomials and additional convex pieces rather than only changing seeds.
Training depth 3 and holdout depth 4; finite depth is not the human or
mathematical motion space. Across 960 views/profile, all 4 profiles have
clear=160, reject=329, unknown=471; no classification mismatches,
falseClear or falseReject relative to uniform baseline. The unknown rate is
important: these conservative whole-range bounds do not guarantee discovery
of a geometry-clear path. Compare false-clear/reject to an independent
oracle as well as uniform parity in the test suite.

```sh
node --test pitchlab-worker/polynomial-pose-sweep.test.cjs
node pitchlab-worker/polynomial-pose-sweep-benchmark.cjs
```

Tests independently evaluate power coefficients by Horner, direct rigid
transforms and actual simultaneous box vertex projections. They include
over 100,000 checks of transformed corners against continuous bounds,
endpoint PVA differentiation, nonzero pivot sign transitions, parabolic
interior collision despite clear endpoints, pure rotating-toe collision,
floor and inter-foot crossing, grazing, missing premises, degenerate bounds,
and strict actual rejection witnesses. Dense static probes of certified-clear
paths are **falsification checks only**; the continuous bound supplies the
certificate, not the probes. Test results and profiles are synthetic
numerical candidates, never completed gameplay improvement loops.

Local reproducible numerical reference (single-process, host-specific):
mode 0 work proxy 10,532,734; mode 1 6,973,802; mode 2 4,472,932;
mode 3 4,730,070. For mode 2, normalized mean per-fixture loss is
0.5925867468493018 (train) and 0.370943664579916 (holdout); mode 3 gives
0.7586881736921551 and 0.3500102768043412 respectively. Four interleaved
search-only wall-time repetitions had medians 521.51, 418.84, 291.87 and
321.62 ms. Wall timings differ by host and test load; these medians are
not worker wall-time or gameplay performance.
