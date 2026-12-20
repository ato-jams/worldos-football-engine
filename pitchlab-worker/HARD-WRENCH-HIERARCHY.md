# Independent synthetic hard-wrench/control-hierarchy benchmark

This is an artificial mathematical adapter; no player observations, production traces, production parameter values, internal UI, or claims of matching a live character are included. The result is a static instantaneous feasibility test, **not** a model of falling, full-body dynamic balance, contact acquisition, recovery, or impossibility for a human. A smaller-normal-force witness is not permission to execute an altered vertical body acceleration. Every fixture and its seed is generated for this benchmark alone.

## Contract

Two fixed, convex coplanar pressure patches are represented by their convex hulls, allowing empty, point and segment patches. Let total normal force be `N`, horizontal force be `F`, CoM horizontal projection be `C`, height `h`, common isotropic Coulomb coefficient `mu`, aggregate horizontal actuator cap `A`, and per-foot normal caps `cap0,cap1`. The test assumes zero requested roll/pitch moment about the CoM and independent admissible pressure and shear, not general distributed contact wrench feasibility. A positive normal force requires a reference pressure point

`p = C - h F/N`.

The physical interval for the first foot's normal-load fraction `a` is the intersection of `[0,1]`, `[a_prev - rate*dt, a_prev + rate*dt]` when a known preceding positive total normal exists, `[1-cap1/N, cap0/N]`, and the actual contact availability constraints (a missing patch or zero cap cannot carry load). Across a known preceding zero normal, normalized load share has no reference; no artificial previous fraction is imposed. Missing assumptions and nearly contradictory numerical boundaries report `unknown`, not automatic success. The geometry at this interval's endpoints contains all allowable weighted pressure points: the convex hull of `a*x+(1-a)*y` over interval endpoints and corresponding patch vertices. Every intermediate weight is a convex combination; conversely, convex combinations of labelled points reconstruct admissible pressure centers for both feet and the load fraction. Direct pair enumeration handles point/segment patches and zero-load foot endpoints without requiring a full-dimensional hull. Under the stated friction allocation assumption, force feasibility reduces to the intersection of that hull and the disk centered at `C` with radius `h*min(mu,A/N)`. If a candidate point is admissible, a per-foot witness apportions horizontal force in proportion to normal load; pressure moments, normal sums, force sums, caps, shear, slew and actual patch containment are checked.

The scheduled share interval (a control deadline) and optional capture-pressure halfplanes are **not** part of the hard hull/disk. Compute hard, scheduled-only, capture-only, and joint intersections independently. If joint is empty yet hard is nonempty, a nearest hard force witness can be returned separately from blocked control goals; it is not classified as meeting those goals or as safe balance. No substitution is allowed for hard-empty. `N=0` gives only zero force under unilateral contact and finite friction, and undefined normalized share / CoP, not a reused support value nor balance success. When requested positive `N` is hard-empty, a relaxed cap bound at `N→0+` preserves actual contact, zero caps and prior-share slew, but removes finite positive caps' lower limits on share. Under this same static model its disk radius is `h*mu` (or 0 for zero actuator cap). If the broad set is empty, all positive `N` under those assumptions are empty. Otherwise construct a smaller positive `N` witness with upper bounds `cap_i/share_i` for loaded feet and `A*h/|p-C|` where the norm is nonzero, then recheck the original constraints at that new `N`. If a witness is not established numerically, report `unknown`; no full-body extrapolation.

Euclidean projection checks the feasible target, disk radial boundary, every disk-clipped pressure edge, and nearest point to disk center. Reported projection and force are unique for a nonempty closed convex intersection; per-foot pressure and share need not be unique. Same-coordinate runs retain canonical reconstructed witnesses when a larger set's solution is reused in a tighter set. The candidate benchmark compares against the exhaustive same-solver mode 0 and constructive physical guards on every view. Unit tests independently validate feasibility against another public lifted pressure solver and a separate one-dimensional analytic oracle. These independent tests are not run on every benchmark view. Degeneracy is not removed or converted into area support.

## Candidate search

- 0: all four intersections solved separately (baseline).
- 1: memoize hulls for equal physical share intervals.
- 2: reuse a nearest point from a larger set only if its witness satisfies the tighter set (then it is also the tighter set's minimizer).
- 3: hull memoization plus subset reuse.
- 4: joint-first after hard; if joint has a witness, both individual controls are feasible. Their individual nearest force is not returned by this API and need not be computed. If joint fails, independently inspect controls.

The benchmark uses independent oracle decisions and force/witness checks, same synthetic training and distinct holdout fixtures (48 and 32 seeds; 24 views per fixture including transformations). The holdout changes geometry and time-step family. No candidate earns credit for an unverified change in feasibility or physical reaction. `workProxy = pairs + clipVertices + edgeVisits + witnessTrials` is a deterministic illustrative operation count, not FLOPs. Local run (Node 24, shared environment):

|mode|workProxy / 1,920 views|mean normalized work loss|median search-only ms (5 interleaved runs)|false pass / false reject / mismatch|
|---|---:|---:|---:|---:|
|0|419410|1.000000|550.8|0 / 0 / 0|
|1|248943|0.604529|508.6|0 / 0 / 0|
|2|239180|0.566346|364.5|0 / 0 / 0|
|3|194370|0.462854|284.6|0 / 0 / 0|
|4|191506|0.455492|344.4|0 / 0 / 0|

All four candidates passed local worker eligibility under the declared task; mode 4 minimizes work proxy and had training/holdout loss 0.453321/0.458747, but mode 3 had lower measured median runtime on this host. Absolute times are shared-machine measurements, not CI or production latency. The adapter's eligibility objective is work proxy, so actual timing must remain separate. Tests also include 900 generated analytical 1-D cases, 160 interior 2-D checks against the existing public independent lifted solver and additional decided boundary cases. Scope limits include no differential friction, anisotropic actuator directions, non-coplanarity, nonzero moment, contact pressure coupling, angular acceleration budget, whole-body support kinematics, or measured human values.

## Reproduce

```
node --test pitchlab-worker/hard-wrench-hierarchy.test.cjs
node pitchlab-worker/hard-wrench-hierarchy-benchmark.cjs
node pitchlab-worker/run.cjs
```

The benchmark locates its task in the active queue or completed history. Worker eligibility is candidate comparison only, not product adoption or any completed development loop.
