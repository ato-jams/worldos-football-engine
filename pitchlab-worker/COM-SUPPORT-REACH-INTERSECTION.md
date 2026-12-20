# Necessary simultaneous COM/support/contact reach disks

## Scope and nonduplication

Before producing a detailed low-speed ground-contact candidate, test whether
its **free terminal body position** can possibly be reached and simultaneously
lie within the maximum leg-length bounds of a fixed support ankle and a
specified target swing ankle. This is not the earlier candidate-curve
PVA/Cartesian reach check or the known terminal point/velocity envelope:
no terminal COM point or velocity is chosen in the certificate. Existing
contact frontier and articulated swing adapters evaluate reach and support
for particular proposed paths. Here we reject an empty intersection for
*all* possible terminal COM points under explicitly stated fixed geometry.

No real human lengths, private game code, archive data or anatomical/force
model is used. The ground-contact goal is an ankle position of the
synthetic candidate, **not a ball-center position** relabeled as an ankle.

## Necessary geometry

Use a fixed-step semi-implicit horizontal COM proxy p (a 2-vector),
actual entry velocity v, step period dt, remaining integer steps n, and
existing hard horizontal acceleration cap A for this same proxy.

For any bounded acceleration sequence (including changing direction),

    p[n] = p[0] + n dt v[0]
           + dt^2 sum(k=1..n) (n-k+1) acceleration[k]

so by the triangle inequality the reachable terminal proxy must be in a
disk centered at C0=p[0]+n dt v[0], with radius
R0=A dt^2 n(n+1)/2. This does not constrain the terminal velocity and
is a necessary over-approximation, not a body-controller solution.

Let the terminal proxy height be fixed at h and the known hip joint offsets
from it be os, oc (3-vectors, including lateral and vertical offsets).
For a fixed support ankle S and maximum support leg reach Ls, the 3D
distance from that joint to S cannot exceed Ls. At the terminal time this
defines a disk centered at C1=Sxy-osxy with radius

    R1=sqrt(Ls^2 - (h+osz-Sz)^2).

If the vertical separation strictly exceeds Ls, the candidate is already
impossible. For target swing ankle C and its maximum leg length Lc, the
same reasoning gives C2=Cxy-ocxy and R2. These are *upper reach bounds*
only; they do not certify support balance, minimum reach, joint angle,
ankle articulation, collision, load or friction.

If any pair are disjoint, the combined set is empty. But all three pairs
can overlap while **no common point exists**. For any three nonnegative
weights w[i] summing to one define cbar=sum(w[i]*C[i]). A point in every
disk would satisfy

    sum_i w[i] (||p-C[i]||^2-R[i]^2) <= 0.

The left hand side equals

    ||p-cbar||^2 + sum_{i<j} w[i]w[j]||C[i]-C[j]||^2
                 - sum_i w[i]R[i]^2.

A strictly positive constant part proves the entire intersection empty.
The translation-invariant pair-distance formula avoids subtracting large
absolute coordinate squares. Test ten predetermined nonnegative weight
vectors (equal weights, permutations of three asymmetric choices)
without solving a detailed path or choosing a terminal point. For example,
three equal disks with equilateral centers at separation 1.85 radii
overlap pairwise but have empty triple intersection; a second asymmetric
fixture requires nonuniform weights. These certificates are not complete:
when insufficient to prove empty, use exact.

The certificate expands disk dimensions and applies extra strict numeric
margin. It never treats an equality, tangency or uncertainty as rejection.
The proxy, offsets, terminal height, both ankle positions, velocity/dt/
horizon and sampled acceleration contract must be known, with no
unaccounted body-to-hip offset/rotation or moving support ankle. Otherwise
fall through to exact. If the contact ankle can vary, certify only the
candidate's fixed target (or use a separately proven outer set), not the
nominal ball position or all alternative contacts.

## Independent verification and retained guards

The independent exact geometry reference generates circle centers and
isolated pair boundary intersections and tests them against all disks,
using expanded disks to classify near-boundary uncertainty. Any nonempty
compact intersection either contains a circle center or an isolated pair
boundary point (coincident/contained disks reduce to fewer boundaries).
It does not use weighted residuals. A strict certificate is forbidden
against either a possible or uncertain geometry reference, even when a
particular exact path could otherwise fail.

If the reference has an interior point, the synthetic candidate uses
constant horizontal acceleration to its selected point and independently
integrates the realized samples. Every support leg length along its path,
terminal swing leg length, acceleration, artificial flat normal load
mass*g and horizontal Coulomb limit mu*mass*g are checked. These synthetic
force checks are not an actual human force or support dynamics model.
They are deliberately retained when the geometry is inconclusive. Neither
certificate can return pass.

Tests include 1,500 independently constructed bounded horizontal
acceleration sequences with known terminal length-reachable support and
swing ankles, zero disks, exact/near tangent and vertical limits, unknown
premises, horizontal rotation/reflection/translation, and retained
friction/load/path rejection. The independent witness only demonstrates
the necessary terminal geometry, not full supported motion.

20 training and 20 holdout seeds, 14 recipes each: 560 artificial conditions.
The held-out 280 are 20 pass, 220 reject, 40 unknown under the exact
synthetic candidate checks. Both candidate profiles preserve every outcome
and forbid geometry contradiction, false reject (including unknown), and
false pass.

| Held-out result | Exact-only | Pair/vertical | Add weighted triple |
|---|---:|---:|---:|
| Exact geometry/candidate calls | 280 | 180 | 140 |
| Exact physical-path samples | 5,483 | 5,483 | 5,483 |
| False reject / false pass | 0/0 | 0/0 | 0/0 |
| Geometry contradictions | 0 | 0 | 0 |
| Local median pipeline time, ms | 10.29 | 9.29 | 8.84 |

The triple adds 40 eliminated exact geometry/candidate calls beyond pair
checks. Total 140/280 eliminated (50%); the 80 true rejects that need exact,
all passes and all unknowns remain. **No path-sample savings are claimed**:
the independent exact geometry already avoided rolling out geometrically
empty sets. Local timing reflects the actual synthetic pipeline including
geometry, not injected heavy work. Node 24.24.0, 7 alternated batches of
40 traversals after 20 warm-up traversals per profile, median per traversal.
It is hardware-dependent and not a worker criterion or a game-speed
claim. Worker still executes the independent reference for every row;
its verification calls are not counted as avoided pipeline work. Worker
loss is the exact-call fraction, not a budget mixing work types.

## Integration checklist (not integrated)

Identify a candidate with an exact fixed terminal support and swing ankle
target, same actual starting horizontal position and velocity, fixed
height/known hip offsets and existing sampled acceleration/maximum reach
limits. Derive offsets/height/ankle targets from actual candidate state;
if variable or unknown, do not apply a nominal constraint. Only a strict
empty-set witness may reject that candidate before expensive generation.
No position substitution, change of constraints, load/force bypass,
automatic success or claim about all human motion. Check actual same
candidate set, geometry/class errors, exact generation counts, subsequent
support/joint/friction/contact/ball and recovery guards, and measured
end-to-end runtime before adoption. If the real pipeline already tests
this set cheaply, no substantial compute gain may remain.

```sh
node --test pitchlab-worker/com-support-reach-intersection.test.cjs
node pitchlab-worker/com-support-reach-intersection-benchmark.cjs
node pitchlab-worker/run.cjs
```
