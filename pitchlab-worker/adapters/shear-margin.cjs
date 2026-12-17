'use strict';

const { solve } = require('./shear-couple.cjs');

function evaluate({ limit }, fixture) {
  if (!Number.isFinite(limit) || limit <= 0 || limit > 1) {
    throw new RangeError('limit must be a fraction in (0, 1]');
  }
  const { samples, span, angle, offset, mu, drive, phase } = fixture;
  const left = [-span * Math.cos(angle) / 2, -span * Math.sin(angle) / 2];
  const right = left.map(value => -value);
  let valid = true;
  let peak = 0;
  let beforeEnergy = 0;
  let referenceEnergy = 0;
  let candidateEnergy = 0;

  for (let index = 0; index < samples; index++) {
    const t = index / (samples - 1);
    const transfer = t * t * (3 - 2 * t);
    const load = [700 * (1 - transfer), 700 * transfer];
    const totalShear = [
      drive * Math.sin(Math.PI * t + phase),
      drive * 0.37 * Math.cos(Math.PI * t),
    ];
    const center = [offset + 0.1 * Math.cos(Math.PI * t), offset * 0.8];
    const sample = { L: left, R: right, n: load, h: totalShear, center, strength: 1 };

    // If the uncorrected load already exceeds the planned limit, preserve its
    // feasible capacity. The planned limit never enlarges the physical disk.
    const uncorrectedRatio = Math.hypot(...totalShear) / 700;
    const plannedMu = Math.min(mu, Math.max(mu * limit, uncorrectedRatio));
    const reference = solve({ ...sample, mu });
    const candidate = solve({ ...sample, mu: plannedMu });
    beforeEnergy += reference.before ** 2;
    referenceEnergy += reference.after ** 2;
    candidateEnergy += candidate.after ** 2;
    const total = candidate.f[0].map((value, axis) => value + candidate.f[1][axis]);
    valid &&= reference.ok && candidate.ok &&
      total.every((value, axis) => Math.abs(value - totalShear[axis]) < 1e-9);
    if (load.includes(0)) valid &&= candidate.correct === 0;
    for (const [foot, force] of candidate.f.entries()) {
      const magnitude = Math.hypot(...force);
      valid &&= magnitude <= plannedMu * load[foot] + 1e-9;
      if (load[foot] > 0) peak = Math.max(peak, magnitude / (mu * load[foot]));
    }
  }
  const yawRmsBefore = Math.sqrt(beforeEnergy / samples);
  const yawRmsReference = Math.sqrt(referenceEnergy / samples);
  const yawRms = Math.sqrt(candidateEnergy / samples);
  const yawGainRetained = (yawRmsBefore - yawRms) / (yawRmsBefore - yawRmsReference);
  return { ok: valid && yawGainRetained >= 0.65, loss: peak, yawRmsBefore, yawRmsReference, yawRms, yawGainRetained };
}

module.exports = { evaluate };
