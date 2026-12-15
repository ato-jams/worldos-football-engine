'use strict';

const samplingRate = 480;
const delayLimit = Math.round(.018 * samplingRate);
const minStance = Math.round(.14 * samplingRate);
const minSwing = Math.round(.112 * samplingRate);
const clamp = (x, low, high) => Math.min(high, Math.max(low, x));

function evaluate(profile, fixture) {
 const { recoveryLateral, recoveryDistance, otherDistance, span, recovery, other,
  stance, overlap } = fixture;
 const limit = Math.min(delayLimit, stance - minStance, other - minSwing);
 const cadence = clamp((.36 - span / samplingRate) / .06, 0, 1);
 const preference = Math.round(Math.max(0, recoveryLateral - .12) * .12 * cadence * samplingRate);
 const baseline = clamp(preference, 0, Math.max(0, limit));
 // Quintic rest-to-rest path. Positions and durations are fixed synthetic fixtures.
 const demand = (distance, ticks) => {
  const duration = ticks / samplingRate;
  return {
   speed: 1.875 * distance / duration,
   acceleration: 10 / Math.sqrt(3) * distance / duration ** 2
  };
 };
 const at = shift => {
  const a = demand(recoveryDistance, recovery + shift);
  const b = demand(otherDistance, other - shift);
  return { shift, peakSpeed: Math.max(a.speed, b.speed),
   peakAcceleration: Math.max(a.acceleration, b.acceleration),
   accelerationSum: a.acceleration + b.acceleration };
 };
 const reference = at(baseline);
 let selected = reference;
 const acceptable = value => value.peakSpeed <= reference.peakSpeed + 1e-10 &&
  value.peakAcceleration <= reference.peakAcceleration + 1e-10;
 if (profile.optimize && cadence > 0) {
  const objective = value => value.peakAcceleration +
   profile.sumWeight * value.accelerationSum + profile.deviationWeight * Math.abs(value.shift - baseline);
  for (let shift = 0; shift <= limit; shift++) {
   const value = at(shift);
   if (acceptable(value) && objective(value) < objective(selected)) selected = value;
  }
 }
 return {
  ok: overlap > 0 && selected.shift <= limit &&
   stance - selected.shift >= minStance && other - selected.shift >= minSwing &&
   Number.isFinite(selected.peakAcceleration) && acceptable(selected),
  loss: selected.peakAcceleration, overlap, cadence,
  recoveryTicks: recovery + selected.shift, otherSwingTicks: other - selected.shift,
  stanceTicks: stance - selected.shift, ...selected
 };
}
module.exports = { evaluate };
