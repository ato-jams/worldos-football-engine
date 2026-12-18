'use strict';

const dt = 1 / 480;
const intendedClearance = .00025;

function displacement(step, start, stop, lateral, vertical) {
  if (step <= start || step >= stop) return [0, 0];
  const u = (step - start) / (stop - start);
  const blend = (4 * u * (1 - u)) ** 3;
  return [lateral * blend, vertical * blend];
}

function peakDifferences(points) {
  const peaks = [];
  for (let order = 1; order <= 3; order++) {
    points = points.slice(1).map((point, index) => (
      point.map((value, axis) => (value - points[index][axis]) / dt)
    ));
    peaks.push(Math.max(...points.map(point => Math.hypot(...point))));
  }
  return peaks;
}

function evaluate(profile, fixture) {
  const { lateral, vertical, start, tail } = profile;
  const { steps, trough, overlap, normalAngle, floor, drift, curvature } = fixture;
  const stop = steps - tail;
  if (![lateral, vertical, start, tail, steps, trough, overlap, normalAngle, floor, drift, curvature]
    .every(Number.isFinite) || !Number.isInteger(steps) || steps < 20 ||
    !Number.isInteger(start) || !Number.isInteger(tail) || start < 2 || tail < 1 ||
    stop - start < 6 || overlap < 0 || floor < 0 || curvature <= 0) {
    throw new RangeError('invalid synthetic clearance condition');
  }
  const base = [], shifted = [];
  let gap = Infinity, floorGap = Infinity, maxShift = 0;
  for (let step = 0; step <= steps; step++) {
    const u = step / steps;
    const original = [.11 * u + drift * Math.sin(2 * Math.PI * u),
      floor + .036 * Math.sin(Math.PI * u) ** 2];
    const [y, z] = displacement(step, start, stop, lateral, vertical);
    const nominalGap = curvature * (step - trough) ** 2 - overlap;
    gap = Math.min(gap, nominalGap + y * Math.cos(normalAngle) + z * Math.sin(normalAngle));
    floorGap = Math.min(floorGap, original[1] + z);
    maxShift = Math.max(maxShift, Math.hypot(y, z));
    base.push(original);
    shifted.push([original[0] + y, original[1] + z]);
  }
  const peaks = peakDifferences(shifted);
  const baseline = peakDifferences(base);
  // The synthetic safety envelope admits the baseline's small near-contact
  // residual and limits added motion. Positive clearance is scored separately.
  const ok = floorGap >= 0 && gap >= -overlap - 1e-12 && maxShift <= .003 &&
    peaks.every((value, order) => value <= baseline[order] * 1.04 + 1e-9);
  return { ok, loss: Math.max(0, intendedClearance - gap), gap, floorGap, maxShift, peaks };
}

module.exports = { displacement, evaluate };
