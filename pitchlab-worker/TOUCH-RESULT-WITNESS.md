# Synthetic immutable TouchResult witness

This worker task uses only public, generated numbers. It does not import game files, Sites data, motion-archive records, human measurements, external APIs, or AI services.

## Contract

- A result binds the actual contact by both immutable event ID and current event index. Duplicate IDs, mismatches, missing fields, nonfinite values, invalid subtick time, inconsistent impulse, or malformed vectors fail closed.
- One internal, nonzero-impulse event can be owned once only when its plan token and contact leg match the active plan. The API consumes or quarantines the exact ID at its first identity-bound observation, before validation or ownership classification. A second call with the same ledger is rejected even if zero impulse, external source, other leg, or an invalid witness is later edited. A replay, replaced/consumed plan, malformed ledger, external contact, other-leg contact, or zero impulse is never plan-owned.
- The artificial witness snapshots tick plus subtick fraction, leg/source/token, shoe position, recoil velocity, ball velocity before/after, end-ball position, contact normal, and impulse. Rigid translation applies only to positions; velocities, normal, and impulse rotate/reflect but do not translate.
- Returned results and nested vectors are deeply frozen. Later mutation or reordering of the source event graph cannot change them.
- Results remain deterministic under event enumeration reversal, left/right reflection, and rigid rotation/translation.
- Every evaluation has an explicit four-view capture/audit budget. Work is charged before a view runs; an integer shortfall returns `unknown-budget` without executing excess views, while a missing or malformed budget returns `unknown-capability` with zero calls.

## Matrix

There are 16 training and 16 independent holdout recipes. They cover owned left/right contacts, zero impulse, external and other-leg contacts, ID/index mismatch, replay, missing witness fields, duplicate IDs, invalid subtick time, nonfinite and nonunit values, impulse inconsistency, multiple events, plan replacement, malformed vectors, and delayed alias mutation.

Five candidates independently add copying, deep freezing, exact identity binding, and strict fail-closed validation. The baseline plus five candidates across 32 recipes produces 192 profile/recipe cells. The runner repeats each cell for determinism, while each evaluation checks four views, for 1,536 capture/audit views before unit-test repetitions.

Passing establishes only these software ownership and immutability properties on the explicitly typed artificial two-vectors above. It does not represent a full runtime ball-state object and does not prove external override behavior, human feasibility, collision realism, motion quality, runtime integration, or acceptance of a game change.

```bash
node --test pitchlab-worker/touch-result-witness.test.cjs
node pitchlab-worker/run.cjs
```
