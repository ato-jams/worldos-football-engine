# Synthetic observed-work v2 budget envelope

This public artificial task validates an admission contract over the exact
`pitchlab-observed-work/v2` aggregate schema. It contains no game source, Sites or
archive data, human measurements, credentials, external service, technique label,
or claim about physical feasibility.

## Exact observation boundary

Only these mutually exclusive primitive work kinds are budgetable:

- `body-step`, `ball-step` — integration
- `strike-solve` — solve
- `mesh-sample`, `pose-sample` — sample
- `candidate-build` — candidate
- `sort-items` — item
- `shadow-tick` — iteration

`calls` is invocation telemetry and remains separate from `work`. Snapshot
`total` is the unweighted sum of heterogeneous observed work and is checked for
integrity only; it is never read as a budget. Frames contain only per-kind work
credits. Trace entries are bounded by `maxEntries`; overflow increments
`droppedEntries` and clears `traceComplete` without truncating aggregate calls or
work. Scoring compares aggregate calls/work and domain results, never trace
entries or their digest.

## Admission contract

- Primitive work is charged before its artificial execution.
- Credits, terminal reserve and continuation state are maintained per work kind.
- Optional exploration cannot consume work reserved for finalization.
- A resumed frame continues at its owned cursor without recharging prior work.
- Excess recursive call depth fails closed before observing deeper calls or work.
- Rejected, exceptional and early-return work remains charged.
- Missing observation capability returns `unknown`; it is not infeasibility.
- Snapshots have the exact v2 units, coverage, aggregate and bounded-trace fields,
  and are recursively frozen and detached from live mutation.

## Matrix

Training and holdout each contain 16 distinct generated recipes. Holdout uses
seed-derived dispatch scopes and probes absent from training. Cases cover shallow
and nested calls, all eight primitive kinds, unequal per-kind demand, optional
fan-out, replan, finalization reserve, resume, recursion, reject, exception,
early return and unobservable capability.

The baseline and five candidates exercise per-kind accounting, phase reserve,
resume, recursive bound and precharge. An iterative oracle constructs expected
aggregate results independently from the adapter's recursive plan builder. One
worker evaluation contains 32 recipes × 6 profiles = 192 cells; every cell is
evaluated through five invariant views (960 primary views), plus determinism and
guard tests.

## Limits

This task validates software accounting on artificial inputs. It cannot choose a
human-realistic finite budget, demonstrate complete runtime coverage, establish a
physical success or failure, or justify adoption in the game. Runtime use still
requires separate integration and physical-regression evidence.
