'use strict';
// Synthetic translating centres plus independent position bounds per axis.
const norm = p => Math.hypot(...p);
const point = (f, t) => f.from.map((x, i) => x + f.delta[i] * t);
const distance = (f, t) => norm(point(f, t).map((x, i) => Math.max(0, Math.abs(x) - f.bounds[i])));

function exactClearance(f) {
  const edges = [0, 1];
  f.delta.forEach((d, i) => {
    if (!d) return;
    for (const sign of [-1, 1]) {
      const t = (sign * f.bounds[i] - f.from[i]) / d;
      if (t > 0 && t < 1) edges.push(t);
    }
  });
  edges.sort((a, b) => a - b);
  let closest = Infinity;
  for (let k = 1; k < edges.length; k++) {
    const lo = edges[k - 1], hi = edges[k];
    // Between face crossings the squared distance is quadratic.
    let slopeNorm = 0, interceptTimesSlope = 0;
    point(f, (lo + hi) / 2).forEach((x, i) => {
      if (Math.abs(x) <= f.bounds[i]) return;
      slopeNorm += f.delta[i] ** 2;
      interceptTimesSlope += (f.from[i] - Math.sign(x) * f.bounds[i]) * f.delta[i];
    });
    const t = slopeNorm ? Math.max(lo, Math.min(hi, -interceptTimesSlope / slopeNorm)) : lo;
    closest = Math.min(closest, distance(f, t));
  }
  return closest - f.radius;
}

function evaluate({depth, mode}, f) {
  if (!Number.isInteger(depth) || depth < 0 || depth > 12 || ![0, 1, 2].includes(mode) ||
      !['from', 'delta', 'bounds'].every(k => Array.isArray(f[k]) && f[k].length === 3 && f[k].every(Number.isFinite)) ||
      f.bounds.some(x => x < 0) || !Number.isFinite(f.radius) || f.radius <= 0 ||
      !Number.isFinite(f.reserve) || f.reserve < 0) throw new RangeError('invalid sweep condition');
  const limit = f.radius + f.reserve;
  const travel = norm(f.delta), padding = norm(f.bounds);
  let calls = 0;
  function certify(lo, hi, remaining) {
    calls++;
    const mid = (lo + hi) / 2;
    const gap = distance(f, mid);
    if (gap <= limit) return false;
    const halfTravel = travel * (hi - lo) / 2;
    let lower;
    if (mode === 0) lower = norm(point(f, mid)) - halfTravel - padding;
    else if (mode === 1) lower = gap - halfTravel;
    else {
      const a = point(f, lo), b = point(f, hi);
      // Each independently minimized component lower-bounds every point.
      lower = norm(a.map((x, i) => {
        const y = b[i], least = x * y <= 0 ? 0 : Math.min(Math.abs(x), Math.abs(y));
        return Math.max(0, least - f.bounds[i]);
      }));
    }
    if (lower > limit + 1e-12) return true;
    if (!remaining) return false;
    return certify(lo, mid, remaining - 1) && certify(mid, hi, remaining - 1);
  }
  const accepted = certify(0, 1, depth);
  const exact = exactClearance(f);
  return {ok: !accepted || exact > f.reserve, loss: Number(!accepted && exact > f.reserve) + calls / 100000,
    exact, accepted, calls};
}

module.exports = {evaluate, exactClearance};
