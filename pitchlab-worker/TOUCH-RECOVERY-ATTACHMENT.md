# Synthetic touch-to-recovery attachment

This public adapter verifies a software causality boundary only. It does not contain PitchLab game source, owner-restricted archive data, credentials, human measurements or a physical-feasibility claim.

The artificial state machine checks that an internal impulse TouchResult is bound to the same live plan object, token, event object, event ID/index, leg and impulse; that a private tick payload is consumed before invoking recovery; and that recovery occurs only in the touch-core phase before kinematics commit and finish. Replays, late delivery, plan replacement, malformed identity and callback failure fail closed or remain unknown. The published record is detached and recursively frozen.

The worker compares a baseline and five finite profiles on separate generated training and holdout recipes. Candidate comparison is not a game adoption or a completed PitchLab improvement.
