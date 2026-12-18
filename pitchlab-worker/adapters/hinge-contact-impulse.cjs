'use strict';

// Synthetic two-body contact with an optional single hinge in body A.
// All inputs are SI. The reference applies a unit wrench to the hinge
// and computes the resulting normal velocity at the contact point.
const dot = (a, b) => a.reduce((sum, value, i) => sum + value * b[i], 0);
const cross = (a, b) => [
  a[1] * b[2] - a[2] * b[1],
  a[2] * b[0] - a[0] * b[2],
  a[0] * b[1] - a[1] * b[0],
];
const scale = (v, factor) => v.map(value => value * factor);

function evaluate(profile, fixture) {
  const {arm, axis, normal, load, inertia, masses, closingSpeed} = fixture;
  const translational = 1 / masses[0] + 1 / masses[1];
  const mobile = 1 - load;
  const moment = cross(arm, normal);
  const referenceRotation = scale(axis, dot(moment, axis) * mobile / inertia);
  const referenceMobility = dot(cross(referenceRotation, arm), normal);
  const referenceImpulse = closingSpeed / (translational + referenceMobility);
  const trialMobility = profile.mode === 2 ? dot(axis, moment) ** 2 * mobile / inertia
    : profile.mode === 1 ? dot(moment, moment) * mobile / inertia : 0;
  const impulse = closingSpeed / (translational + trialMobility);
  const residualSpeed = -closingSpeed + impulse * (translational + referenceMobility);
  const normalWork = -.5 * closingSpeed * impulse;
  return {
    ok: [impulse, residualSpeed, normalWork].every(Number.isFinite) &&
      impulse >= 0 && normalWork <= 0 && translational > 0 &&
      (load < 1 || trialMobility === 0),
    loss: Math.abs(residualSpeed),
    impulse,
    referenceImpulse,
    residualSpeed,
    normalWork,
  };
}

module.exports = {evaluate};
