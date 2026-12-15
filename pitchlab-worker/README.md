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

Merging a changed approved queue to main starts the worker automatically. For manual runs, select continuous and start from task_index=0, cursor=0. Set repository variable PITCHLAB_LOOP_ENABLED=false to pause. Each successful nonempty batch that has further work schedules its successor using workflow_dispatch after a 60-second wait. Jobs are serialized; runner queuing can add delay. Source revision stays pinned for the full queue. To stop, set PITCHLAB_LOOP_ENABLED=false and disable/cancel runs; a pending continuation may need cancellation. Failures stop and require inspection; resume from the failed task and cursor after fixing it. GitHub hosted capacity, free-runner acceptable-use limits and billing remain applicable; do not run idle or duplicate work to fill time. Use a self-hosted runner for true continuous computation if desired.
