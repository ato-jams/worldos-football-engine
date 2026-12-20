# PitchLab independent development worker

## Responsibility boundary

This public repository can host self-contained, publicly approved simulation code and test fixtures. Never copy owner-restricted Sites files, raw research data, credentials, private videos, or unlicensed material here.
- Delegate deterministic physics/controller regression, repeated candidate evaluation, parameter calibration, contact/reach/support checks, reproducibility and measurement summaries.
- The design owner selects evidence, defines the physical target and hard guards, approves ranges, and integrates the winning patch into the authoritative PitchLab project. UI and motion archive stay in Sites.
- Candidate comparison is not a completed development loop. A real improvement requires changing the authoritative code, before/after comparison and regression review.

## Queue contract

Add approved work to queue.json via reviewed PR. Each task has id, evidence (source and observed versus estimated status), adapter (adapters/*.cjs), baseline parameter object, separate training and holdout fixture arrays (each with unique id), explicit finite candidate patches, batchSize (1–25), minImprovement (>0), maxHoldoutRegression (>=0). Each adapter exports evaluate(profile, fixture) returning {ok, loss, ...measurements}. Loss is nonnegative and lower is better; hard guards must represent the same physical constraints for baseline and candidate. No synthetic fixture is empirical evidence. Independent held-out cases must not drive repeated adjustment of the same candidate set. Candidate ranges, fixtures and scoring remain fixed for a run. Distinct IDs alone do not prove independent evidence: reviewers verify independence and provenance.

The first approved work item is a numerical convergence check using the extracted PitchLab v0.72 ball core (model equations and constants only; no measured or private archive records). It compares executable internal substep configurations with the same 480 Hz external frame using generated training and separate regression conditions. The finer-step reference is a simulated numerical reference, not empirical evidence. It incurs additional computation. Empty queue exits without restart. The worker never changes main or publishes Sites. Reports are Actions artifacts, with pinned source commit, task hash, unchanged baseline, all evaluations, hard-guard status and accepted candidates. Pick the best across batches only after review; a candidate is not a production change.

## Execution

Run locally:
  node --test
  node pitchlab-worker/run.cjs

Merging a changed approved queue to main starts the worker automatically. For manual runs, select continuous and start from task_index=0, cursor=0. Set repository variable PITCHLAB_LOOP_ENABLED=false to pause. Each successful nonempty batch that has further candidates schedules its successor using workflow_dispatch after a 60-second wait. After the final candidate batch, a hash-checked workflow step moves exactly that task from `tasks` to `completedTasks`, commits the queue transition, and explicitly dispatches the next approved task when one remains. An empty `tasks` array is a successful no-op and never schedules continuation. Jobs are serialized; runner queuing can add delay. Source revision stays pinned within one active task. To stop, set PITCHLAB_LOOP_ENABLED=false and disable/cancel runs; a pending continuation may need cancellation. Failures, stale task hashes, archive push conflicts, branch-protection rejection, or next-dispatch failure stop and require inspection; resume only after fixing them. GitHub hosted capacity, free-runner acceptable-use limits and billing remain applicable; do not run idle or duplicate work to fill time. Use a self-hosted runner for true continuous computation if desired.

### Bounded parallel execution

The canonical report and candidate/holdout rules are identical for serial,
threaded and distributed execution. Baseline is evaluated once per batch
(two deterministic evaluations per fixture); candidate ranges do not overlap.
Adapters must be pure, process/order-independent functions of their cloned profile and fixture (no mutable globals, time, randomness, I/O or external services). A central process validates exact index/profile/fixture coverage and computes
all eligibility, deltas, tie breaks and cursor. The adapter smoke is not a proof of purity; reviewers must verify full condition parity for each new adapter. Missing, duplicate, malformed,
nonfinite, nondeterministic or failed results stop the batch. An effective
profile (not raw patch key order) is the candidate identity.

- Small arithmetic batches stay serial by default. For batches of at least
  four candidates with baseline measurement time >=50 ms, use up to four
  Node worker threads, bounded by available CPU. An explicit
  `PITCHLAB_WORKERS=1..8` override is available for controlled local testing.
  Physical timings/losses stay in report.json; scheduler timing is separate
  in execution.json.
- For expensive independent work, reviewers may set optional
  `matrixShards: 2..8` on the approved queue task. The prepare job pins the
  source/task hash and computes the baseline; nonoverlapping GitHub runner
  shards execute their assigned indices, with up to four threads per shard.
  Aggregate checks the plan digest, source, exact shard/fixture coverage and
  recomputes the canonical report before saving it. Only a successful upload
  and successful aggregate can trigger the 60-second continuation. A partial
  final batch never allocates more shards than candidates.
- Runner matrix is opt-in: do not allocate multiple hosted jobs for cheap
  calculations whose runner provisioning/artifact overhead dominates. Choose
  the smallest useful shard count based on measured cost and memory. Free
  GitHub hosted capacity, concurrency, time limits and billing still apply.
- CI tests serial/thread/matrix report equality, representative approved adapter serial/reordered/isolated parity, worker failures/timeouts,
  tampered/missing/duplicate results, baseline/holdout constraints,
  determinism and exact coverage. The separate matrix protocol CI also
  exercises real Actions artifact exchange using a synthetic arithmetic
  fixture; these fixture comparisons are not development candidates.

Keep the active approved queue pinned. Retry only failed/incomplete work and
do not count retries as new candidates. Artifact identity is sourceCommit,
taskHash, start and end; execution.json is diagnostic metadata, not a score.

### Compact readback and accounting

The comparison artifact also contains `summary.json`, a compact index of all
candidate profiles, scores, actual guard/holdout rejection reasons, worst
holdout regression, best index and exact counts of candidate/profile-fixture
pairs and deterministic repeat calls. The Action step summary and a single
`PITCHLAB_SUMMARY` log line expose the same triage data without loading all
trajectory samples. Use the full report for adoption; summaries never replace
full physical evidence, Sites regression or actual integration. The counts
include baseline evaluations as indicated, but exclude CI plumbing tests and
do not turn candidate counts into development-loop counts.

### Independent post-contact admission checkpoint

See [POST-CONTACT-ADMISSION.md](POST-CONTACT-ADMISSION.md) for the synthetic P08–P10 evidence, finite budget, refusal/unknown distinction and checkpoint parity model. This is bookkeeping and endpoint-admission verification, not full-body motion generation or evidence of Sites adoption.

### Independent candidate phase duration

See [PHASE-DURATION-ENVELOPE.md](PHASE-DURATION-ENVELOPE.md) for the finite-clock candidate duration search using fixed normalized load-share intervals, a rate-limited scalar witness, and sampled PVA material-point guards. It does not establish physical motion, launch/contact/recovery, or human feasibility. Use only where the timing and material-point premises match the full controller.

### Independent hard-wrench/control hierarchy

See [HARD-WRENCH-HIERARCHY.md](HARD-WRENCH-HIERARCHY.md) for a synthetic instantaneous positive-normal-force pressure hull/disk oracle, physical share slew separate from deadlines and optional capture, zero normal handling, and candidate solution reuse. It does not establish full-body dynamics, risk, recovery or human feasibility.

### Independent terminal landing necessary-condition geometry

See [TERMINAL-LANDING-GEOMETRY.md](TERMINAL-LANDING-GEOMETRY.md) for artificial simultaneous terminal OBB convex-piece unions, defined full-sole normal/plane band, ball center uncertainty, strict sphere/solid and inter-foot overlap proof, conservative unknown, and equivalent geometric pruning. Endpoint-only; no path, body, force, anatomy or production adoption claim.

### Independent continuous swept-path necessary-condition geometry

See [CONTINUOUS-SWEPT-PATH-GEOMETRY.md](CONTINUOUS-SWEPT-PATH-GEOMETRY.md) for continuous no-new-contact intervals, exact piecewise-quadratic sphere distance and synchronized moving OBB SAT time intervals, certified inner/outer and position/rotation bounds, conservative unknown and equivalent pruning. No trajectory, force, recovery, biological feasibility or production adoption claim.

### Polynomial pose-to-sweep envelope

See [POLYNOMIAL-POSE-SWEEP.md](POLYNOMIAL-POSE-SWEEP.md). For explicit synchronized power polynomials of a rigid piece's reference position, unwrapped yaw/pitch, sign-selected pitch pivots, and ball position, common-degree Bernstein bounds derive the continuous center-chord and fixed-axis errors needed by `swept-path-geometry`. This supplies a formerly external premise; it is not discrete PVA sampling or a single touchdown test. Synthetic independent Horner/rigid-transform/simultaneous projection tests and strict reject witnesses; sampled clear-path probes can only falsify a certificate. Missing premises and ambiguous bounds are unknown. Floating-point EPS is engineering slack, not a directed-rounding proof; adaptive mode's uniform reference parity is registered-fixture evidence, not mathematical equivalence. Test work proxy and wall-time separately: no gameplay or human feasibility claim. Run `node --test pitchlab-worker/polynomial-pose-sweep.test.cjs` and `node pitchlab-worker/polynomial-pose-sweep-benchmark.cjs`.

### Independent closed column mesh bridge

See [MESH-SURFACE-BRIDGE.md](MESH-SURFACE-BRIDGE.md) for a validated restricted convex paired-rim mesh, derived same-centre inscribed solid prism and containing AABB, fixed pivot-rule premise, explicit boundary/solid distinction, and continuous exact-surface query parity under triangle AABB/BVH pruning. No private geometry or human measurements; no claim of production adoption. The loss counts exact triangle distance calls; extra bounds/tree work and wall time are separate.

### Independent anchored expanded-query world enclosure

See [ANCHORED-QUERY-BOUND.md](ANCHORED-QUERY-BOUND.md) for a conservative world-space rejection before the unchanged expanded local query, including sign-selected pitch pivot displacement, domain fallback, strict equality and CPU/wall microbenchmark. Exact null/non-null and downstream tuple parity are mandatory. The loss is retained local-query fraction, not production runtime or physical motion fidelity. Public artificial data only.

### Grounded low-speed ball tube and signed-pivot Lipschitz interval bounds

See [GROUND-TUBE-LIPSCHITZ.md](GROUND-TUBE-LIPSCHITZ.md) for a bounded grounded free-ball reach premise, artificial substep trajectory checks, tube-subtracted fixed-ball solid clearance and conservative midpoint/endpoint continuous interval certificates. Compare coarse, geometry-tight and pitch-sign-specific angular displacement radii; no previously certified baseline clear lost. Additional clears require the constructive bound and independent falsification probes. Budget exhaustion or unsupported domain is unknown. Deterministic operation proxy and microbenchmark only, not production speed, contact, force or human validation.
