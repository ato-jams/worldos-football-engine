'use strict';

function evaluate({ retreat }, f) {
  if (!Number.isFinite(retreat) || retreat < 0 || retreat > 0.03) {
    throw new RangeError('retreat must be in [0, .03] metres');
  }
  const { samples, duration, distance, entrySpeed, lateralArm, transferStart, transferEnd, mu } = f;
  const dt = duration / (samples - 1);
  const mass = 75;
  const normal = mass * 9.81;
  const positions = Array.from({ length: samples }, (_, k) => {
    const t = k / (samples - 1);
    const position = distance * t ** 3 * (10 - 15 * t + 6 * t ** 2);
    const incoming = duration * entrySpeed * (t - 6 * t ** 3 + 8 * t ** 4 - 3 * t ** 5);
    const correction = retreat * (t / (7 / 11)) ** 7 * ((1 - t) / (4 / 11)) ** 4;
    return position + incoming - correction;
  });
  let peakYaw = 0;
  let traction = 0;
  let ok = Math.abs(positions[0]) < 1e-10 && Math.abs(positions.at(-1) - distance) < 1e-10;
  for (let k = 1; k < positions.length; k++) {
    ok &&= positions[k] >= positions[k - 1];
    if (k + 1 === positions.length) continue;
    const t = k / (samples - 1);
    const transfer = Math.min(1, Math.max(0, (t - transferStart) / (transferEnd - transferStart)));
    const rightShare = 0.5 * transfer ** 2 * (3 - 2 * transfer);
    const force = mass * (positions[k + 1] - 2 * positions[k] + positions[k - 1]) / dt ** 2;
    const moment = -lateralArm * (1 - 2 * rightShare) * force;
    peakYaw = Math.max(peakYaw, Math.abs(moment));
    traction = Math.max(traction, Math.abs(force) / normal);
  }
  return { ok: ok && traction <= mu, loss: peakYaw, traction, lastStepSpeed: (positions.at(-1) - positions.at(-2)) / dt };
}

module.exports = { evaluate };
