# Coupled candidate phase duration: finite-slew load interval and PVA point

A public artificial numerical experiment to avoid trying impossible phase durations. This is neither a technique selector nor a body/contact controller. The earlier variable-load pressure interval task checks one time point, and the earlier discrete PVA task checks an already chosen trajectory. Here the variable is **duration**, on the same finite clock grid for baseline and every candidate; the admissible load path is checked across multiple stations. No Sites source, private geometry, human measurements, licenses, assets, contact events, or private replay data are used.

## Premises and equations

Let phase duration be `T = n dt`; all normalized stations `u_i` used for rejection must be exact points on every candidate clock. The expected normal load share `a_i` at each station must lie in a known interval `I_i=[L_i,U_i]`. All intervals (including entry/exit when known) must be independent of `T` for a reused bound. With nonnegative share slew `r` in 1/s, a necessary condition for every pair `i<j` is

```
max(0, L_j - U_i, L_i - U_j) <= r T (u_j - u_i)
```

Indeed, any admissible `a_i,a_j` have separation at least the interval gap and at most the slew budget. With `r>0`, the maximum of these quotients over **all** station pairs is the exact minimum duration for the scalar continuous piecewise-linear load path through these station intervals. Sufficiency follows from independent forward reachability:

```
R_0 = I_0
R_j = I_j ∩ [lower(R_{j-1}) - r T Δu, upper(R_{j-1}) + r T Δu]
```

If every pair condition holds, none of the lower endpoint constraints propagated from earlier stations can exceed an earlier or the current propagated upper endpoint, so all `R_j` are nonempty. A backward clamp produces a constructive trajectory and the original intervals and slew are checked again. With `r=0`, the intersection of all intervals must be nonempty. Adjacent pairs and entry/exit pairs alone are not enough (an explicit nonlocal squeeze test distinguishes them). The implementation subtracts a conservative `1e-7` **share gap** slack before division, and declines unusable arithmetic, so the reported `minimumDuration` is a lower estimate of the mathematical exact boundary, not an authorization to admit a candidate.

For a simple pressure-geometry subset, two fixed equal-width rectangular patches centered at `-s/2` and `s/2` have longitudinal half-width `h`. The target resultant CoP `c` on their common centerline yields `a0 = 0.5-c/s` and `[max(0,a0-h/s), min(1,a0+h/s)]`. A separate test cross-checks 72 transformed rectangles against the existing independent vertex-mixture pressure oracle. Force, load caps, moving CoP, pressure geometry, COM/capture and contact geometry of a live body may constrain or change these intervals. If they change with T, recompute the intervals for each T; do not reuse this bound. Unknown clock/premises decline the reusable certificate. Empty interval sequences, impossible constraints, and no solution in the finite time grid do not imply physical impossibility outside the stated scope.

The path oracle is a 3D quintic endpoint P/V/A polynomial in Bernstein form plus an artificial degree-six zero-endpoint-P/V/A displacement bubble. It reconstructs sampled velocity and acceleration from actual point differences at the fixed `dt`; it does not infer continuous extrema. The sample predecessor velocity is the supplied entry velocity. A translation-invariant necessary speed bound is `T ≥ distance / Vcap`. If all endpoint velocities and accelerations vanish and the normalized stations belong to the same material point and same clock, the fixed normalized path permits a stronger necessary bound `T ≥ sum(chord lengths) / Vcap`. Otherwise only the endpoint distance is available, and even that is declined without known fixed endpoints/material point/clock. This does not transfer to a rotating-foot collision proxy, angular acceleration, joint motion, COM or ground forces without corresponding actual inputs and guards.

The exact numerical comparison here checks **both** sampled PVA and scalar load feasibility on every candidate not rejected by a conservative timing bound. A `pass` is a point-and-share result only, never launch, release, contact, recovery, human feasibility or game acceptance. When applying to a real planner, use only guards proven necessary for the *actual* controlled material point, clock, intervals, support geometry and force conditions, and keep the full shadow test. Candidate mode is a numerical evaluation strategy, not a physical action choice.

## Worker queue

`synthetic-coupled-phase-duration-envelope` uses fixed 10 training and 8 distinct seed/clock/grid holdout fixtures. Each fixture has 12 views, each view 18 discrete time choices (3,888 durations per profile). Test views include nonlocal squeeze, zero slew, borderline equality, swapped support roles, rigid geometric transforms, nonzero endpoint PVA, variable-duration load constraints, unavailable premises, repeated load fluctuations and the fixed-rectangle CoP case. Holdout uses other station counts, clocks and time grids. No data is empirical. Every profile must preserve every duration's result class, minimum accepted duration, and witness residual; zero false pass and false rejection are hard numerical guards.

- 0: oracle, point samples first, then exact forward/backward share trajectory.
- 1: adjacent and entry/exit lower bound, plus same oracle.
- 2: all-pairs load lower bound, plus same oracle.
- 3: 2 plus necessary point distance bound.
- 4: exact share check first, then point samples (no reusable bounds).
- 5: 3 with exact share-first order.

Loss is the ratio of actual finite-difference path-sample calls to reference path-sample calls for each fixture. Pair tests, scalar forward/backward visits, chord evaluations, exact-trial calls and timing are separately reported; this is a work proxy rather than an absolute operational cost. Candidate training improvement ≥0.005 and each holdout loss may not worsen. Worker `evaluate` includes independent baseline recomputation for parity, so its wall-clock overhead is not the proposed search-only runtime.

## Reproduce and known local results

```
node --test pitchlab-worker/phase-duration-envelope.test.cjs
node pitchlab-worker/run.cjs
node pitchlab-worker/phase-duration-envelope-benchmark.cjs
```

The test file has 19 tests, including 500 generated schedule feasibility checks and the 72 pressure-mixture references. The approved worker task retains all profiles and fixtures as archival queue evidence. In the pre-PR local run, 5/5 candidates eligible; every duration matches across all modes, false-pass and false-reject counts both 0. With 3,888 durations, projected work was:

| mode | PVA point samples | Exact trial calls | Pair tests | Forward + backward share visits |
|---|---:|---:|---:|---:|
|0|1,593,080|3,888|0|32,186|
|1|1,390,689|2,976|1,340|29,747|
|2|1,323,504|2,567|4,720|29,238|
|3|1,322,116|2,427|4,720|29,238|
|4|1,299,266|3,888|0|38,689|
|5|1,298,054|2,427|4,720|31,601|

Mode 5 also evaluates 1,160 station chords and 6,804 lower-bound comparisons. It has mean training loss 0.758018 and holdout 0.816959 vs baseline 1. Search-only median wall time (5 interleaved runs after warm-up, shared local host; non-deterministic diagnostic only) was mode 0=1191 ms, 1=1037 ms, 2=994 ms, 3=988 ms, 4=979 ms, 5=1016 ms. The simplest load-first order can already save substantial work; the all-pairs certificate saves additional complete trial calls, but overhead may dominate cheap arithmetic. No reliable real body search time reduction is certified here. The full worker comparison includes independent oracle validation and is not equivalent to search-only latency.

This experiment does not complete a development loop in the authoritative application. It addresses a finite scalar timing contract, not the complete support transfer/placement problem. Integration, dynamic support validation, a physical model for changing pressure, body and foot joints, collisions, both participants and real human evidence are separate.
