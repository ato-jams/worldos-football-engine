'use strict';

// Fixture height is a generated cubic in normalized time, in millimetres.
function interval(curve, subdivisions) {
  const [base, speed, quadratic, cubic] = curve;
  const height = u => base + u * (speed + u * (quadratic + u * cubic));
  const acceleration = u => 2 * quadratic + 6 * cubic * u;
  let lowerBound = Infinity;
  for (let i = 0; i < subdivisions; i++) {
    const a = i / subdivisions, b = (i + 1) / subdivisions;
    const curvature = Math.max(0, acceleration(a), acceleration(b));
    lowerBound = Math.min(lowerBound,
      Math.min(height(a), height(b)) - curvature / (8 * subdivisions ** 2));
  }
  const roots = [];
  if (cubic === 0) {
    if (quadratic !== 0) roots.push(-speed / (2 * quadratic));
  } else {
    const discriminant = 4 * quadratic ** 2 - 12 * cubic * speed;
    if (discriminant >= 0) for (const sign of [-1, 1])
      roots.push((-2 * quadratic + sign * Math.sqrt(discriminant)) / (6 * cubic));
  }
  const actual = Math.min(height(0), height(1), ...roots.filter(x => x > 0 && x < 1).map(height));
  return {lowerBound, actual};
}

function evaluate({subdivisions}, {curves, margin}) {
  if (!Number.isInteger(subdivisions) || subdivisions < 1 || subdivisions > 16)
    throw new RangeError('subdivisions');
  const trials = curves.map(c => interval(c, subdivisions));
  const falseAcceptance = trials.filter(r => r.lowerBound >= margin && r.actual < margin - 1e-12).length;
  const missed = trials.filter(r => r.actual >= margin && r.lowerBound < margin).length;
  const meanGap = trials.reduce((sum, r) => sum + r.actual - r.lowerBound, 0) / trials.length;
  return {ok: falseAcceptance === 0 && trials.every(r => r.lowerBound <= r.actual + 1e-12),
    loss: meanGap + missed / trials.length, falseAcceptance, missed, meanGap};
}
module.exports = {evaluate, interval};
