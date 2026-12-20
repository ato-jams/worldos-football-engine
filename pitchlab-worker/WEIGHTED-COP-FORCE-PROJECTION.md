# Synthetic weighted two-foot CoP / horizontal force projection

## Narrow engineering contract

This is a public artificial static *contact-wrench component* problem, not a human-force dataset, biomechanics model, motion planner, or game implementation. It can check or project one proposed horizontal force for **fixed** normal loads and an independently prescribed roll/pitch moment during a coplanar support sample. No human GRF values, private source, internal traces, motion archive, or human force calibration are used.

Inputs in one common horizontal frame:

- Two fixed **convex** planar pressure patches (P_i), interpreted as allowable foot pressure resultants, not merely shoe proxy spheres.
- Prescribed finite, nonnegative normal loads (N_i) within supplied caps; (N=N_1+N_2>0). Fixed normal shares; no inference of loads or caps.
- Known isotropic shear limits (r_i=\mu_i N_i); independent pressure centers and shear vectors within each disk. No torsional friction or coupling between pressure and shear.
- COM horizontal reference (p), height (h>0), specified roll/pitch moment (M=(M_x,M_y)) about that reference, horizontal force request (F^*).
- Patches, load and moment must describe *the same* sample and coordinate frame. No yaw constraint; no noncoplanar/different terrain planes, moving/unknown patch, pressure/traction coupling, uncertain moment or adjustable load shares.

Under those assumptions the allowable aggregate CoP set is the weighted Minkowski sum
(C=w_1P_1+w_2P_2), (w_i=N_i/N). Shear disks sum to the centered disk (D_R) with (R=r_1+r_2). The moment relation for a ground contact lever arm ((c-p,-h)) is
(M_x=N(c_y-p_y)+hF_y), (M_y=-N(c_x-p_x)-hF_x).
Hence (c=p+(-M_y,M_x)/N-hF/N).
The feasible projected horizontal force set in this narrow model is
(S=(N/h)(p+(-M_y,M_x)/N-C)\cap D_R).

For every feasible (F,c), the pressure witness can recover (c_i\in P_i) with (c=\sum_i w_ic_i); for (R>0), choose (F_i=(r_i/R)F), ensuring each disk constraint and exact total force. With (R=0), both shear vectors are zero. This witnesses roll/pitch and normal-load/shear/pressure constraints only. It deliberately says nothing about yaw, joint torques, actual pressures, angular momentum, activation, acceleration/body reach, injury thresholds, contact transition, or supporting a person.

The inversion is valid only if the actual application's contact model permits these independent resultants. A proxy shape or unknown torque does not establish this. If an implementation's force, moment, pressure or contact constraints differ, do not use this as a sufficient condition or replace them by this projection. On unknown/borderline premises preserve the existing exact guard/physical solver and report unknown; never treat an intended or projected force as a demonstrated contact.

## Algorithms (same bounded fixtures)

- **0**: reference pairwise weighted vertex sums, convex hull, then exact convex projection. For the projection enumerate the nearest point on every polygon-edge subsegment clipped to the friction disk, plus the independent disk projection and an interior request. If the optimum is on a polygon edge it is in one of the enumerated segments; otherwise it is the independent disk projection or the interior request. Empty-set detection is the distance from the origin to the polygon beyond (R).
- **1**: merge scaled convex edge vectors in polar order to build the same Minkowski sum, strict interior identity shortcut; else reference.
- **2**: merge edges, identity, then independent nearest disk projection if strictly in the polygon; independent nearest polygon projection if strictly in the disk; or prove empty if the closest polygon point lies strictly outside the disk. All other geometry, both-active optima or numerical boundary cases run the exact reference. The shortcut tolerance is four times the reference scaled tolerance. Small positive radii within tolerance also use the reference.
- Status fields are separate: `set = nonempty/empty/unknown`, `desired = pass/reject/unknown`. A projected point (not necessarily the requested force) can be returned for a nonempty set with ambiguous requested boundary status. Unknown is **not** pass. Explicitly invalid load caps give empty/reject only outside tolerance; missing/unsupported premises or zero total normal force give unknown; a near-tangent intersection gives unknown.
- Numeric scope: two convex patches of 3–16 supplied 2D vertices, bounded finite inputs and synthetic geometry of this suite. `EPS=1e-8` scaled numerical tolerance is an engineering tolerance, not a physical/human limit. No exact-arithmetic generalization is claimed at arbitrary scales or degeneracies.

The deterministic score is fraction of conditions still requiring reference/unsupported/unknown paths (counts invalid/unsupported cases conservatively as one call, even when validation exits before geometry). Independent verification runs the reference and decomposes each candidate point; **that comparison overhead is not a claimed saving**. In addition report weighted pair-vertex constructions, cheap merged edge count and projection-boundary enumerations. No wall time in scoring.

## Reproduction

```sh
node --test pitchlab-worker/weighted-cop-force-projection.test.cjs
node pitchlab-worker/weighted-cop-force-projection-benchmark.cjs
# Official worker after queue admission:
QUEUE_FILE="$PWD/pitchlab-worker/queue.json" REPORT_DIR="$PWD/local-results" PITCHLAB_WORKERS=1 node pitchlab-worker/run.cjs
```

20 training and 20 separate seed recipes, 16 views each, 320 cases per split: strictly feasible, disk-only, polygon-only, both-active projection, disjoint, friction boundary, zero share, invalid load cap, unknown load, tangent, zero friction, unknown moment, unequal friction, zero total normal, simultaneous polygon and disk constraints, polygon boundary. Both feet have distinct convex shapes, size variations, rotations, translations, known moment and normal load shares. Holdout differs by seed, not by independent measured distribution. Additional tests check support function directly from original patches (not pair sums), a closed-form rectangular both-active case, mirrors (roll/pitch moment is axial, transforms with determinant), rotation/translation, direct independent pressure mixtures with nearest-point variational inequality, ambiguity/invalid inputs, deterministic and atomic queue admission or archive. None establishes human generalization.

Local deterministic result, same inputs:

| split / metric | 0 | 1 | 2 |
|---|---:|---:|---:|
| training reference/unknown paths | 320 | 280 | 177 |
| holdout reference/unknown paths | 320 | 280 | 181 |
| holdout pair vertices | 7260 | 5860 | 2423 |
| holdout cheap merged edges | 0 | 2520 | 2520 |
| holdout projection-boundary candidates | 2478 | 2038 | 937 |
| holdout desired false reject / false pass / any mismatch | 0/0/0 | 0/0/0 | 0/0/0 |

Holdout desired classes unchanged: 40 pass, 160 reject, 120 unknown; feasible-set classes 200 nonempty, 40 empty, 80 unknown. Candidate 2 maximum projected-force discrepancy 5.89e-13 N, pressure-center reconstruction residual 3.15e-16 m, resultant force residual 5.86e-14 N, roll/pitch moment residual 3.53e-13 N·m. These are artificial numerical residuals, not force measurements. Candidate 1 leaves more reference work and can be slower than reference.

Illustrative local Node v24.24.0 timing, fixed 320-case holdout, warm-up then seven alternated batches of 100 repeated traversals: median 19.26 / 21.37 / 14.40 **ms per traversal** for modes 0 / 1 / 2 respectively. Timing includes input validation and pipeline, excludes comparison oracle and witness check, and varies with runtime/CPU and fixtures. Candidate 2 reduces the counted reference/unknown paths by 43.4%, pair vertices by 66.6%, and enumerated boundary candidates by 62.2%; timing was about 25% lower in this artificial run, not an application benchmark or a CI threshold.

## Integration / adoption boundary

- Map the implementation's *actual* support polygons, normals, normal caps, friction model, reference height/position, known roll/pitch moment, and proposed horizontal resultant into this sample only after proving the above correspondence. Do not substitute geometric shoe proxies, desired loads, or animation poses for these inputs.
- Can serve as an independent numerical check for a target resultant under the bounded contact model; if admissible here, the original downstream support, load, articulated-body, collision, friction, recovery, and next-action checks still must run. If assumptions are unknown, exact/unknown only. If the model permits variable loads, yaw constraints or coupled traction, repeat with a model that preserves those constraints; do not apply a failed fixed-share result to all possible weight transfers.
- The deterministic counts are only opportunity evidence; measure identical current-application cases and actual calls/time plus all physical guards before any adaptation. No game code change, deployment, or movement acceptance is part of this task.
