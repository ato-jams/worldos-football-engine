# Anchored world-space query enclosure (P05–09)

This is a standalone numerical test of a **necessary condition for entering an expanded local query box**, not a shape/human model, a physical contact classifier, a swept-path certificate or a production speedup claim. Public artificial examples only; no game source, measured human data, or private geometry.

Let a local box have bounds l_i,u_i, isotropic scale h > 0, ball radius r >= 0, and nonnegative padding e. The reference first expands by r/h+e, then compares the ball centre transformed to the local frame. With a rigid orthonormal frame A, local query origin o, external reference point c, and candidate centre b, acceptance implies

```
L_i = max(abs(l_i),abs(u_i))*h + r + e*h
R²  = sum_i L_i²
|b-o| ≤ sqrt(R²)
|o-c| = 2|p| |sin(pitch/2)| ≤ min(|pitch|,2)|p|
|b-c| ≤ sqrt(R²) + B
```

Here (p) is the signed pitch pivot distance, and (B) is a conservative upper bound on query-origin displacement. A free origin has zero displacement. Pitch sign selects a pivot only within the known branch interval; outside it use the maximum pivot magnitude. Arbitrary yaw does not change the bound. Thus a strict distance greater than the bound is safe to return null before computing local coordinates. The actual downstream query is otherwise unmodified, including boundary decisions. No force, outcome, timing or trajectory is modified.

Modes:
- 0 unchanged local query.
- 1 worst-case pivot bound, using square root.
- 2 angle-tightened pivot bound, using square root.
- 3 same tightened enclosure, using the positive residual condition `w = D² - R² - B²; w > 0 && w² > 4R²B²`. The positive residual is essential; squaring alone is unsafe.

Finite domain bounds and a scale-aware engineering numerical slack (not directed rounding or a universal proof of IEEE error) deliberately restrict the fast path. Unsupported states must go through the unchanged oracle, not be rejected. Fixed fixtures sample boundaries, distinct pitch pivots, free origin, rotations/translations, different scales and radii, distant and near queries, high coordinates, and unsupported finite states. Tests also independently generate transformed expanded corners. Any unequal output, false reject or false keep fails; passing fixtures do not certify arbitrary inputs. Train and holdout use disjoint seeds; the holdout includes larger coordinate offsets. Loss = deterministic retained local-query fraction; world tests, rejections and local work are reported separately. The microbenchmark uses alternating profile order, reports both CPU and elapsed time, and is independent of worker score. Real speed and full physics parity must be evaluated by the downstream adopter on matched source, states and conditions.

```sh
node --test pitchlab-worker/anchored-query-bound.test.cjs
node pitchlab-worker/anchored-query-bound-benchmark.cjs
```
