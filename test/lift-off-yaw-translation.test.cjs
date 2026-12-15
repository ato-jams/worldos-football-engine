const assert = require('node:assert/strict');
const test = require('node:test');
const {evaluate} = require('../pitchlab-worker/adapters/lift-off-yaw-translation.cjs');
const task = {
  "baseline": {
    "end": 0.55,
    "toeWeight": 0.7,
    "blend": 0,
    "lambda": 0.0008,
    "yawShift": 0
  },
  "training": [
    {
      "id": "oblique-late-lift",
      "n": 68,
      "dx": 0.3,
      "dy": 0.16,
      "yaw": -0.8,
      "amp": -0.045,
      "lift": 0.055,
      "heel": 0.08,
      "toe": 0.17,
      "obstacles": [
        [
          0.3,
          -0.32,
          0.09,
          0.11
        ],
        [
          0,
          0.5,
          0.02,
          0.04
        ]
      ]
    },
    {
      "id": "short-turn-lift",
      "n": 57,
      "dx": 0.24,
      "dy": -0.12,
      "yaw": -0.7,
      "amp": -0.035,
      "lift": 0.065,
      "heel": 0.075,
      "toe": 0.185,
      "obstacles": [
        [
          0.3,
          -0.32,
          0.09,
          0.11
        ],
        [
          0,
          0.5,
          0.02,
          0.04
        ]
      ]
    },
    {
      "id": "long-turn-lift",
      "n": 83,
      "dx": 0.4,
      "dy": 0.2,
      "yaw": -0.9,
      "amp": -0.064,
      "lift": 0.06,
      "heel": 0.09,
      "toe": 0.16,
      "obstacles": [
        [
          0.3,
          -0.32,
          0.09,
          0.11
        ],
        [
          0,
          0.5,
          0.02,
          0.04
        ]
      ]
    }
  ],
  "holdout": [
    {
      "id": "quick-lateral-lift",
      "n": 60,
      "dx": 0.22,
      "dy": 0.19,
      "yaw": -0.9,
      "amp": 0.034,
      "lift": 0.08,
      "heel": 0.08,
      "toe": 0.19,
      "obstacles": [
        [
          0.3,
          -0.32,
          0.09,
          0.11
        ],
        [
          0,
          0.5,
          0.02,
          0.04
        ]
      ]
    },
    {
      "id": "wide-return-lift",
      "n": 76,
      "dx": 0.31,
      "dy": -0.18,
      "yaw": -0.63,
      "amp": 0.048,
      "lift": 0.05,
      "heel": 0.085,
      "toe": 0.175,
      "obstacles": [
        [
          0.3,
          -0.32,
          0.09,
          0.11
        ],
        [
          0,
          0.5,
          0.02,
          0.04
        ]
      ]
    },
    {
      "id": "long-shallow-lift",
      "n": 90,
      "dx": 0.42,
      "dy": 0.11,
      "yaw": 0.46,
      "amp": 0.052,
      "lift": 0.071,
      "heel": 0.07,
      "toe": 0.18,
      "obstacles": [
        [
          0.3,
          -0.32,
          0.09,
          0.11
        ],
        [
          0,
          0.5,
          0.02,
          0.04
        ]
      ]
    }
  ],
  "candidates": [
    {
      "end": 0.48,
      "yawShift": -0.025,
      "blend": 0.45,
      "lambda": 0.0008
    }
  ]
};

test('lift-off comparison starts at a valid rigid-shoe baseline', () => {
  const fixtures = [...task.training, ...task.holdout];
  assert.equal(new Set(fixtures.map(f => f.id)).size, fixtures.length);
  for (const fixture of fixtures) {
    const baseline = evaluate(task.baseline, fixture);
    assert.ok(baseline.ok);
    assert.ok(baseline.fixed);
    assert.ok(baseline.loss > 0);
    const candidate = {...task.baseline, ...task.candidates[0]};
    assert.deepEqual(evaluate(candidate, fixture), evaluate(candidate, fixture));
    assert.ok(!evaluate({...candidate, yawShift: 1}, fixture).ok);
  }
});
