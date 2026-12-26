# Isolated artificial 1v1 learner
Numerical-only reduced body/ball proxy, continuous controller residual and
existing ES worker. No motion archive, drill calibration, full-body system, UI,
credentials or real human observations. The minimal ball integration/contact
kernel and continuous controller/reward formulas correspond to the source
simulation. Ten identical baseline/perturbed synthetic cases (including
mirrored actor and alternate seed/profile) matched complete numeric results
before extraction; not a proof of all future states or human realism.

Train on a single writer, check each generation, save atomically, independently
evaluate against the original CPU on eight fixed cases. Checkpoints are
experimental, never automatically adopted by the main game. A separate
state branch contains public synthetic weights and holdout results only.
The workflow starts every five minutes, with up to four bounded checkpoint
windows per run. Each window fits additional complete generations when time
permits, then runs the unchanged eight-case holdout and publishes a single
atomic snapshot, aiming for roughly one minute between publications. Runtime,
GitHub queue delays and push latency may vary; continuous availability is not
guaranteed. A failed batch does not replace the last published snapshot. No external AI or user device is involved.

## Native parallel execution
The pinned numerical engine, seed sequence, ES update order and holdout stay unchanged. Independent episodes run in native Node worker threads (up to eight, based on available CPUs), with deterministic result ordering and the same per-generation and holdout guards. Each checkpoint window reuses its thread pool. An exact serial/parallel checkpoint and evaluation comparison is required in CI; malformed checkpoints fail closed. The published model remains experimental and the 3D ball / reduced planar body distinction remains unchanged.

## Reward revision R2
Possession transfer: +3/-3; signed progress differential: 0.05 per metre. Goal, out, excessive-touch penalty and physical guards unchanged. R2 uses a new fingerprint and state branch, preserving the prior branch. Only verified old weights transfer; generation, episodes and reward history start separately at zero. Old and new reward scores are not comparable.

## Reward revision R3
Remove excessive-touch penalty completely; touch counting remains telemetry. All other R2 reward terms and physical guards unchanged. R3 gets a new fingerprint and state branch. Only validated R2 weights transfer; metrics and generation counters restart separately. R1 and R2 branches are preserved.

## Reward revision R4
For player reward, the opponent's controlled goalward progress costs 0.1 per metre, replacing the prior 0.05 penalty. Own progress/retreat and opponent retreat remain unchanged. No touch-count penalty. Other rewards, physics, guards and parallel learning remain unchanged. R4 has independent counters and verified R3 weights as a warm start; earlier state branches remain intact.
