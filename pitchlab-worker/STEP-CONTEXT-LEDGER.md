# Synthetic explicit step-context ledger

This independent worker task studies a small, public, fully artificial state machine for a single contact-to-recovery decision. It does not import the game, motion-archive material, private data, external APIs, or AI services.

## Contract under test

- A complete, dynamically consistent collision event is the only way to open a step context.
- The same event ID is consumed once. Exact stale repeats are ignored; conflicting, future, incomplete, or invalid evidence fails closed.
- The live and shadow owners finalize the same P08 contact, P09 recovery, and P10 admission state in the same order without sharing mutable state.
- Recovery belongs to the exact contact context, revision, goal, and ordered work schema. Missing or changed identity cannot inherit an earlier success.
- Every event, replay, recovery, and finalize guard phase is charged once, in order, to a fresh per-frame guard ledger. Every body, collision, recovery, clearance, or candidate work unit is charged to that frame's independent work ledger before its verdict is observed. Rejection does not refund cost.
- A resumable checkpoint may preserve the exact context cursor across frames. It cannot cross a context change.
- Results must be deterministic and invariant to input collection order, left/right reflection, and rigid rotation/translation.

## Artificial matrix

The fixture contains 16 training and 16 holdout recipes. Both splits include successful paths and counterexamples for conflicting contacts, invalid recovery load, changed recovery proof, context revision, invalid unit cost, duplicate/gapped unit order, incomplete frames, future events, malformed composite input, explicit rejection, and unknown capability. Five candidates vary checkpoint resume and bounded checkpoint capacity. Insufficient capacity and capacity without resume are deliberate negative controls.

For a complete worker evaluation there are 192 profile/recipe cells (baseline plus five candidates across 32 recipes). Each cell is evaluated twice for determinism and each evaluation runs live, shadow, reordered, mirrored, and rigid-transformed views: 1,920 adapter runs before the separate unit-test repetitions.

## Limits

Passing this task establishes only the stated software-state and accounting invariants on artificial inputs. Ownership/alias checks are limited to the returned state graph of this synthetic adapter; they do not prove isolation in a game runtime. This task does not establish human feasibility, contact realism, motion quality, game integration, or acceptance of any game change. Candidate adoption remains a separate decision against the source system and its physical guards.

Run locally with:

```bash
node --test pitchlab-worker/step-context-ledger.test.cjs
node pitchlab-worker/run.cjs
```
