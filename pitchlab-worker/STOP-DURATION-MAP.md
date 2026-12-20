# Finite stop-duration map: scalar clearance and sampled acceleration
Standalone artificial numerical comparison. This is a PVA stop-prefix family for a scalar coordinate and affine moving plane, with no production engine source, asset, player data, dynamics, force or friction claim. All durations, limits, coordinates and velocities are generated test values, **not human limits**.

## Contract

Given sample duration dt, n in [3,512], T=n*dt, initial position x, analytic velocity v and acceleration a, end position x+vT/2+aT²/12 and zero end velocity/acceleration, the normalized zero-bias profile reduces to

p(u)=x+vT(u−u³+u⁴/2)+aT²(u²/2−2u³/3+u⁴/4), for 0≤u≤1.

A signed projected plane q(t)=s*(plane+planeV*t−p(t/T)), s∈{−1,1}, and a separate scalar finite-difference acceleration guard are used. At every exact timestamp t_k including the initial point, reject for negative clearance beyond EPS=1e-9. For k≥1, compute velocity from consecutive sampled positions, acceleration as the consecutive velocity difference divided by the current step. At k=1, use the input *actual previous sampled velocity* instead of substituting the analytic initial velocity. Reject if absolute sampled acceleration exceeds cap+EPS. The finite set of admissible durations, unknown subset and shortest admissible duration are outputs; rejection is only for this artificial sampled scalar contract. This is not the continuous derivative acceleration, vector norm, joint/rigid-foot trajectory, shoe/ball clearance, swept collision, load or support. A signed plane is not a sphere or an actual moving contact surface. A narrow sample pass is not production feasibility.

The full reference constructs general quintic coefficients from endpoint PVA conditions (including optional nonzero endpoint bias), evaluates all candidate durations independently and scans from earliest to latest sample until the first strict violation. Alternating unequal step times are explicit artificial fallback examples, and their differences are used at both velocities. Invalid premises return unknown, never reject. Domain is bounded as coded. No comparison guarantees global optimal duration outside this finite set.

## Candidate modes

- Mode 0: exact chronological scan for every duration.
- Mode 1: evaluate the last clearance sample before scanning. Reject early only on an actual strict reference witness; otherwise fall back to the exact scan. Cache reused positions.
- Mode 2: quartic critical-point ordering. Partition derivative cubic by its quadratic turning points and bisect sign changes. Include neighboring integer sample times. For k≥2 with equal dt the finite difference of the quartic is quadratic:
  - coefficient of u²: 12 c4*h²/dt²;
  - coefficient of u: (6 c3*h²−24 c4*h³)/dt²;
  - constant: (2 c2*h²−6 c3*h³+14 c4*h⁴)/dt², where h=1/n.
  Check endpoints and neighboring samples of the vertex; k=1 uses previous sampled velocity. Predict the most violated clearance or acceleration witness across these points, but evaluate it again with general reference coefficients and exact guard before rejection. Root estimates, approximate ranking, and no apparent violation cannot prove anything: all non-witness states fall back to the exact scan. Near-boundary speculative rejection prohibited (8*EPS slack).

Nonzero endpoint bias or nonuniform sample clock always follows the reference in both candidates. Because a fast rejection requires a strict sampled reference witness, root inaccuracies can miss a possible speedup but cannot cause a new rejection in the scalar reference. This design preserves duration classifications, not chronological first failure reason (the fast witness may be a later failure). If a caller needs full trajectory, first failure, recovery, or detailed collision evidence, replay remains mandatory.

## Evaluation and scope

48 seeded training records, 32 independently seeded holdout records (different duration grids, sample rates and translation ranges). Each record has 16 scalar views ×20 exact candidate durations; mixtures of moving and fixed planes, signed reflection, stationary/inward/outward motion, acceleration variation, near-threshold samples, nonzero endpoint bias, unequal clock and invalid inputs. Arrays intentionally include both large and small reserves to exercise late and early failures. Stable identical duration partition, shortest admissible, unknown labels and actual violating witnesses are hard guards. Additional tests compare an independently evaluated boundary-condition basis, test near-threshold semantics, reflection, actual previous velocity and arbitrary unsupported clocks/bias.

Loss = total distinct exact reference position evaluations across all views/durations divided by the corresponding baseline count, including cached witness/fallback computations; this is not net operation count or runtime. Guard checks, approximate polynomial evaluations, root steps, fast rejects, scans, unsupported and boundary fallbacks are independently recorded. A mode may reduce full position evaluations but spend *more* total compute. The separately run alternating-order CPU/wall benchmark makes that distinction. No candidate is game-adopted by selection here; any production application must first establish exact timestamp, actual-state and geometry correspondence, preserve all downstream guards, compare authentic execution traces and show real computational benefit without new false acceptance or rejection. Numerical margins are engineering slack, not rigorous directed-rounding proof.

```sh
node --test pitchlab-worker/stop-duration-map.test.cjs
node pitchlab-worker/stop-duration-map-benchmark.cjs
```
