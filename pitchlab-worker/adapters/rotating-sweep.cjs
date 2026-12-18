'use strict';

// Synthetic geometry in metres. A spherical tip rotates about a fixed axis.
// Its centre and a second sphere share their height at the target angle.
function fixtureGeometry({radius, targetRadius, range, nearest, vertical, combinedRadii}) {
  if (![radius,targetRadius,range,nearest,vertical,combinedRadii].every(Number.isFinite)
      || radius <= 0 || targetRadius <= 0 || range <= 0 || range > Math.PI
      || nearest <= 0 || nearest >= 1 || combinedRadii <= 0) throw new RangeError('fixture');
  const gap = u => {
    const offset = u - nearest;
    const radial = 2 * Math.sqrt(radius * targetRadius) * Math.sin(range * offset / 2);
    return Math.hypot(radius - targetRadius, radial, vertical * offset) - combinedRadii;
  };
  // The exact minimum is attained at nearest. Both the angular and axial
  // contributions are nonnegative and vanish there.
  return {gap, exact: Math.abs(radius - targetRadius) - combinedRadii,
    travel: radius * range + Math.abs(vertical)};
}

function evaluate({depth, tighten}, fixture) {
  if (!Number.isInteger(depth) || depth < 0 || depth > 14 || ![0, 1].includes(tighten)) {
    throw new RangeError('profile');
  }
  const {gap, exact, travel} = fixtureGeometry(fixture);
  let samples = 0;
  const result = (lo, hi, level) => {
    const middle = (lo + hi) / 2;
    const distance = gap(middle);
    samples++;
    // A chord is no longer than arc length. Here angle changes linearly,
    // so the rotational and axial paths are orthogonal at every sample.
    const delta = (hi - lo) / 2;
    const motion = tighten
      ? Math.hypot(2 * fixture.radius * Math.sin(fixture.range * delta / 2),
        fixture.vertical * delta)
      : travel * delta;
    if (distance > motion + 1e-12) return true;
    if (distance <= 0 || level === depth) return false;
    return result(lo, middle, level + 1) && result(middle, hi, level + 1);
  };
  const accepted = result(0, 1, 0);
  const missed = !accepted && exact > 0;
  return {ok: !accepted || exact > 0, loss: Number(missed) + samples / 100000,
    accepted, exact, samples, missed};
}
module.exports = {evaluate, fixtureGeometry};
