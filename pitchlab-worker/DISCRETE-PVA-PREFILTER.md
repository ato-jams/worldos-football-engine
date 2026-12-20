# Discrete PVA rejection before costly geometry

## Scope and equations

This public artificial test evaluates a finite family of 3D endpoint
polynomial paths; it does not contain game source, player data, archive
material or measured human thresholds.

Let u = j/N, T = N dt. The point path is

```
p(u) = p0 + (p1-p0) K(u) + T v0 I(u) + T v1 E(u)
        + z L * 64 u^3 (1-u)^3 + n R * T^2/2 u^2 (1-u)^3
K=10u^3-15u^4+6u^5
I=u-6u^3+8u^4-3u^5
E=-4u^3+7u^4-3u^5
```

At tick 1, test both `|(p1sample-p0)/dt - v0|/dt` and
`|(p1sample-p0)/dt - priorVelocity|/dt`. At later ticks, test
`|p[j]-2p[j-1]+p[j-2]|/dt^2`. The synthetic guard is 350 m/s²,
not a human physiological limit. For the cached modes, the same linear
combination of vector weights can be applied to cached basis finite
differences before constructing any rotating cuboid or collision samples.

A finite numerical margin scales with coordinate/velocity/path magnitudes
and sample period. An inadmissible numerical envelope returns uncertainty;
it does not reject a candidate. A sample greater than cap + margin can
witness rejection. Otherwise unchanged complete samples must still run,
including the exact acceleration guard and geometry. This is an
implementation-level conservative slack with independent reference testing,
not a rigorous error bound for an external geometry implementation. The
synthetic paths do not establish between-tick safety or human feasibility.

## Finite profiles

| Mode | Algorithm |
|---|---|
| 0 | Reference: exact sampled positions, rigid box/sphere/reach/floor geometry, then exact discrete guard |
| 1 | Full independent point preflight with exact sampled positions before reference |
| 2 | Cached finite-difference basis, full scan before reference |
| 3 | Cached basis, likely witness positions first then full scan before reference |
| 4 | Cached basis, at most five witness positions before reference; incomplete scan never proves feasible |
| 5 | Same reference evaluated in exact guard-first order, no preflight |

For every mode, a retained path uses the same reference evaluation and
ranking, and every independently pre-rejected path is checked against a
separate exact point guard in verification (excluding this verification cost
from proposed execution counts). The final feasible path set and best
index/value must equal baseline exactly. A candidate with a new valid
acceleration witness can have had a different earlier geometric rejection;
do not present the prefilter witness as the original guard order.

## Tests and metrics

The fixed worker queue has 16 training and 16 separately seeded holdout
fixtures, 304 finite paths/fixture (including four near-threshold controls).
Vary duration, sampling period, start/end positions and velocities,
pre-impact velocity, lifting, retreat, orientation and translation. A
paired reflection/rotation/translation test is separate from the queue.
Paths use synthetic rotating rigid-box sphere distance, floor and reach
checks, not articulated IK, contact, support reaction, moving mesh sweep or
player behavior. Existing tests remain unchanged.

The loss counts actual rotating-box geometry calls, not a wall-time
estimate. Report separately guard samples, cache rows, false rejects,
feasible-set equality, best path equality, and uncertainty. The candidate
that minimizes geometry calls need not be fastest: a full preflight can
add more work than it saves. The wall-clock benchmark is separate from
deterministic eligibility, uses warm, interleaved/reversed profile order
and three repeats per fixture, and reports p50/p95 milliseconds.
Worker runs on cheap tasks do not allocate a matrix of hosted runners.

Run:
```sh
node --test pitchlab-worker/discrete-pva-prefilter.test.cjs
node pitchlab-worker/discrete-pva-prefilter-benchmark.cjs
node pitchlab-worker/run.cjs
```

### Local diagnostic (Node 24, artificial holdouts)

| Mode | Geometry calls | Guard samples | p50 ms | p95 ms |
|---|---:|---:|---:|---:|
| 0 | 159103 | 157453 | 29.659 | 79.478 |
| 1 | 153612 | 416587 | 45.817 | 117.481 |
| 2 | 153612 | 416587 | 31.880 | 75.560 |
| 3 | 153612 | 415410 | 33.417 | 88.557 |
| 4 | 153768 | 170840 | 28.616 | 79.845 |
| 5 | 157132 | 159103 | 26.281 | 73.507 |

All accepted sets (1243 holdout paths / 1088 training paths) and selections
match, independently checked false rejects 0. The strongest geometry-count
reduction is about 3.5%, NOT a demonstrated speedup. Mode 5 reduced median
and p95 in this local diagnostic; mode 4 reduced median but not p95. CPU
timing varies by machine/load. Optimize only where physically identical
reference behavior and real workload savings are established.

## Transfer acceptance

A downstream integration must check point reconstruction against actual
geometry at every sampled candidate, estimate a conservative numerical
error envelope or fall back, preserve exact physical survivor set and
search ranking, and distinguish early independent witness from original
ordered rejection. Compare measured counts per primitive, CPU p50/p95
with/without observation, and exact selected contacts, recovery, continuous
sweeps and whole-body/support/ball guards in independently rerun existing
scenarios and adversarial holdouts. Do not loosen a guard, shorten the
required path, or use this synthetic result to certify human realism.
No deployment or adoption is implied by this repository comparison.
