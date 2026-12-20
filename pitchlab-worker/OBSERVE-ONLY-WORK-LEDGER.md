# Synthetic observe-only work-ledger topology

This public worker task studies accounting across an artificial nested controller call graph. It imports no game source, Sites data, motion-archive records, human measurements, external API, or AI service.

## Contract

- The ledger is threaded from one root context through nested body, collision, recovery, clearance, candidate, and replan calls.
- A work unit is charged immediately before its synthetic execution.
- Already executed work is never refunded when a branch loses, rejects, returns early, or throws.
- Sibling branches may use the same local work ID; their span lineage keeps entries distinct.
- Observe-only instrumentation cannot alter domain output, selection, call order, or call count.
- A public readback is recursively frozen and detached from the live ledger.
- Repeated execution, sibling collection order, artificial left/right relabelling, and inert rigid/repeat tags produce the same canonical result.

## Artificial matrix

Training and holdout each contain 16 generated recipes: shallow success, three-level success, sibling fan-out, loser discard, nested replan, four phase-specific rejections, candidate rejection, body and nested exceptions, early return, sibling local-ID collision, aliased-payload mutation, and unknown capability. The alias case mutates the live input object after publication and checks that a detached frozen snapshot retains the original payload. Holdout recipes use seed-derived dispatch wrappers and probes that do not occur in training; the adapter therefore evaluates distinct call graphs rather than relabelled training cases.

The baseline disables context threading, pre-execution charge, retained failed-branch work, and detached snapshots. Five finite candidates probe those capabilities and include a missing-thread negative control. Intermediate scores need not be monotone: exposing more incorrectly ordered nested work can be worse than omitting it. Loss is computed only from observed domain, exact ledger-order, lineage, retention and detachment mismatches against a separate structural oracle; there is no score attached merely to enabling a flag. A full worker evaluation contains 192 profile/recipe cells. The worker repeats each cell for determinism, and each adapter evaluation uses five invariant views, for 1,920 primary adapter views.

## Limits

This is software-state and accounting evidence on artificial inputs only. It does not prove game integration, physical feasibility, human movement quality, an appropriate finite budget, or a completed PitchLab improvement. The observe-only ledger must first be integrated into the authoritative runtime and shown byte-neutral before any budget can influence a physical decision.
