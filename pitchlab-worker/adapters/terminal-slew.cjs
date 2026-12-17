'use strict';
const {simulate} = require('./terminal-follower.cjs');

// Generated fixtures use a fixed synthetic force model. Compare rate limits
// with the same drive and recovery controller on each fixture.
const reference = {driveCap: 3.3, recoveryGain: 19};
function evaluate(profile, fixture) {
  const base = simulate(reference, fixture);
  const trial = simulate({...reference, ...profile}, fixture);
  const eps = 1e-7;
  const ok = trial.ok && trial.drive <= base.drive + eps
    && trial.brake <= base.brake + eps
    && trial.yawPeak <= base.yawPeak + eps
    && trial.yawRms <= base.yawRms + eps
    && trial.endError <= base.endError + .001
    && trial.endSpeed <= base.endSpeed + .001;
  return {...trial, ok, loss: trial.positiveRiseRate};
}
module.exports = {evaluate};
