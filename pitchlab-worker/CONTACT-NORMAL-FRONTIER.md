# Synthetic contact-normal, time and recovery frontier

An independent P05/P08/P09 screening task, **not** a body model or a replay of a
real football play. No private records or application source are included.
All fixture positions (m), velocities (m/s), masses (kg), rates, pose proxy,
limits and loss weights are artificial. No human feasibility, effectiveness,
or biomechanical threshold is asserted.

## Model and constraints

The origin and axes are attached to the initial hip/shoe frame. An ellipse
represents the translating shoe; its **orientation is fixed**, not optimized.
A second translating ellipse represents the support shoe. The hip and support
ellipse follow constant prescribed velocities. The ball translates freely
with no planar drag and has spherical inertia I=2mr²/5. Vertical support,
ground friction, actual joints/load, rolling resistance, compliance, sustained
contact and whole-body balance are outside this model.

A desired ball velocity selects impulse J=m(v_goal-v_ball). A nonzero impulse
requires a normal in the Coulomb cone around J: |J_t|<=mu*J_n and J_n>0.
The ellipse support point determines the tangent ball/shoe position at candidate
time T. The inverse formula chooses the incoming translating shoe velocity
using normal restitution and effective tangential mass incl. ball spin. The
forward solver independently obtains the actual Bezier terminal position/velocity and the closest point on the ellipse, checks
actual geometric tangency/closing, applies restitution and Coulomb friction,
and computes post-impact ball translation, spin and shoe recoil. Forward
linear/angular momentum, energy non-increase, friction-cone, restitution and
slip guards are measured and recorded. The fixed shoe orientation requires a
constraint angular impulse; this is reported, **not** certified anatomically.
The ball is not positioned or assigned the goal velocity in the forward
solver. Impact occurs only if geometry and relative velocities agree.

Quintic Bezier phases are constructed from the actual state to contact
position/velocity and from the **forward-solved** recoil state to the
prescribed recovery endpoint. Endpoint velocity and position are continuous
except for the contact impulse. Translational speed/acceleration/jerk,
hip-relative reach and all three body-pair non-intersections (striking shoe–ball, striking shoe–other shoe, ball–other shoe) are certified by
Bernstein convex-hull bounds with adaptive bisection (depth 10). For each
interval a separating direction bounds both ellipse support functions or the
ellipse plus ball radius. Certificates use small finite numeric tolerance
and are not interval-arithmetic roundoff proofs. Contacts at tangency or
inside numerical tolerance cannot exclude a zero-depth incidental pre-touch
or post-recontact; a full contact event solver is needed. A failed finite
certificate is rejected/unknown, not a proof of global impossibility.
Impact geometry/conservation is checked separately from recovery.

Input validation, no impulse needed, rejected search, and successful
contact+recovery are separate classes. "No impulse requested" does **not**
certify safety or recovery and never counts as a physical contact.

## Fixed comparison

Base grid 5 contact times × 1 aligned normal × 1 recovery duration. Candidate
grids use nested time nodes 5/9/17/33, normals 1/5/9/17 spanning the *same*
cone, and recovery 1/3/5/9 spanning the same recovery range. 24 purposeful
profiles isolate time, normal, recovery, pairs, then combined and asymmetric
budgets. For zero friction coincident normals are deduplicated. No expansion
of the physical feasible set or relaxation of a guard between profiles.

Loss for certified contact/recovery is:
0.15 (T+R)/(Tmax+Rmax) + 0.30 (incoming speed / speed cap)^2 +
0.30 (max certified acceleration / acceleration cap)^2 +
0.25 (max certified jerk / jerk cap)^2.
No impulse requested has 0 loss; no certified plan has 2. The score is
dimensionless artificial prioritization, not real human quality. Nested
grid improvement is expected from candidate-set inclusion; lower loss alone
does not demonstrate engine or body improvement. Exact contact target error
<=0.02 m/s and strict hard guards are retained. Reported certification node
counts and timings expose search cost.

32 training, 16 frozen holdout inputs: moving ball, target reversal, tiny
impulse, distinct spin/friction limits, tight reach/support lane, moving
support, timing/recoil constraints, invalid or blocked cases. The original
holdout was frozen before extra training was designed; its SHA-256 over
JSON.stringify is 032a77483a8472e5eefa749686c3c89189c4335734d8c7831f45aec52dd17296.
A diagonal reach-constrained training witness was intentionally constructed
to test variable normals, not an empirical or blind evaluation.
Rotation/translation and reflection are tested as invariants separately,
not counted as extra independent input plays. Tests use an asymmetric witness;
fully symmetric exact-score ties may be resolved by iteration order, so no
unique mirror-equivalent choice is claimed for tied multi-solution sets.

Local smoke results (seconds depend on host; one evaluate per case):

| Grid | Train contact+recovery /32 | Train mean loss | Holdout contact+recovery /16 | Holdout mean loss | Time for 48 |
| --- | ---: | ---: | ---: | ---: | ---: |
|5×1×1|19|0.859357|9|0.848132|0.109s|
|9×5×3|21|0.743704|9|0.841556|0.894s|
|17×9×5|22|0.685693|9|0.838768|3.470s|
|33×17×9|22|0.680890|9|0.837835|12.429s|

One no-impulse input in each split (excluded from contact success). Holdout
success count did not increase. The smallest grid that passes each geometry
cannot be inferred from means alone. Independent GitHub worker is responsible
for all 24 profiles, deterministic re-evaluation, hard guards, individual
holdout nonregression and final selection. The local host was shared during this timing run. The 24 selected profiles
are still small enough to use the existing default bounded CPU concurrency
in one runner; wall-time on GitHub must be measured before expanding work. Candidate results remain screening, not adopted changes
or completed PitchLab improvement loops.

## Reproduction

```bash
node --test pitchlab-worker/contact-normal-frontier.test.cjs
node -e 'const t=require("./pitchlab-worker/fixtures/contact-normal-frontier.cjs"); console.log(JSON.stringify({schema:1,tasks:[t]},null,2))'
```

Fixture source and tests remain usable after the active queue has changed.
The tests independently audit contact at Coulomb-cone edges, invalid gap or
receding velocity, no-contact/no-recovery cases, dense path samples, mirrored
and SE(2)-transformed inputs, and representative nested-grid nonregression.

Independent review found an initial or moving other-shoe/ball overlap
false positive in the local prototype. The added relative-trajectory guard
rejects it in both phases; regression includes initial overlap and a crossing
other shoe. Forward impact is evaluated on the actual approach endpoint.
