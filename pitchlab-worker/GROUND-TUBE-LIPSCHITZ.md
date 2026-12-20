# Grounded low-speed ball tube and angular-distance certificate

Public artificial numerical adapter, scoped to bounded low-speed grounded no-new-contact execution windows. No actual shoe mesh, production source, measured player data, or human feasibility claim.

## Ball reach premise

For cap C, strictly downward vertical gravity magnitude G, nonnegative aerodynamic acceleration limit A_a = coeffBound*aeroScale*C²/m, G > A_a, and friction/rolling coefficients μ and ν, every grounded substep's horizontal speed change is bounded by (A_a+(μ+ν)(G+A_a))*dt on a full tick. Thus if S = |v0|+(A_a+(μ+ν)(G+A_a))*dt ≤ C, trapezoidal displacements for at most two explicit support pieces are enclosed in a ball-centre radius R=S*dt (plus numerical slack) about the start. Requires no new contact, no frame geometry, grounded state, bounded aerodynamic/sliding/rolling impulses and compatible substep integration. Positive S*C limits are assumptions, not measurements; endpoint displacement alone does not prove the tube. A strictly stationary, spin-free grounded state has zero displacement in the artificial no-external-force branch. Unsupported state, changed mode, inconsistent endpoint, non-finite configuration or insufficient cap => unknown. The artificial substep sampler independently chooses bounded forces/impulses and checks intermediate endpoints; all segments linearly interpolated and enclosed by convexity. It is not a production ball model.

## Shoe motion premise and comparison

Shoe represented by an artificial convex box; pose interpolates reference translation p, shortest yaw and pitch in [-π/2,π/2]. Pitch pivot is signed by pitch and fixed on either side of zero; free origin uses zero pivot without mode transition. For any shape point x under scaled yaw/pitch with fixed anchor pivot k, yaw derivative magnitude is bounded by h*(abs(k)+norm(x-k*e_x)); pitch derivative by h*norm([x_x-k,x_z]). Norm maxima over convex box corners suffice. At zero pitch the pose is continuous across sign switch. Reference translation contributes its norm. For interval width du, material-point displacement is at most D = (||Δp||+h*(Y*|Δyaw|+P*|Δpitch|))*du. Distance to the moving solid shares that Lipschitz bound for the static initial ball centre. Subtract ball radius and tube R. The exact distance lower bound is used only in the expanded local query box; outside, positive padding is a valid conservative lower gap. The local box does not certify contact. This adapter uses solid distance; production nearest-surface implementations must independently validate inside-solid cases.

For midpoint m and endpoint lower gaps a,b:
- midpoint certificate if gap(m)-D/2 ≥ eps;
- endpoint cone certificate if (a+b-D)/2 ≥ eps;
- otherwise bisect, reuse endpoints, enforce same depth and sample budget. Exhaustion/ambiguous clearance is unknown, not a proved collision or infeasibility. No guard bypass or motion mutation.

Mode 0: coarse valid angular radii. Mode 1: tighter radii from artificial geometry via corner maxima (all relevant pivots). Mode 2: same except tighter pivot-specific radii on subintervals entirely of one pitch sign. Bound work, sample count, distance calls, padding fallback, endpoint/midpoint certificates and unknowns recorded separately. To preserve conservative behavior, no previously certified mode-0 case may become unknown. Newly certified cases require the constructive enclosure, no contrary independent world-coordinate solid distance or tube sample. Dense sampling only falsifies, cannot prove a continuous certificate. Numerical slack is engineering-level, not directed rounding. No production speed or whole-play adoption guaranteed.

Train and holdout seeded independently, larger offsets in holdout. Loss = sample work plus fixed fallback penalty for unknown, normalized by same baseline per fixture. This avoids gaining merely by declining more tasks. A lower deterministic work proxy is not elapsed runtime; measure CPU and wall in the full controller independently.

```sh
node --test pitchlab-worker/ground-tube-lipschitz.test.cjs
```

Run `node pitchlab-worker/ground-tube-lipschitz-benchmark.cjs` for an alternating-order artificial query microbenchmark (not scored, not a whole-game speed claim).
