'use strict';

// Normalized vertical forces and synthetic desired pressure on a unit support segment.
function evaluate({passes}, {samples, pulse, phase, shift}) {
  if (!Number.isInteger(passes) || passes < 0 || passes > 32) throw new RangeError('passes');
  const states = Array.from({length: samples}, (_, i) => {
    const u = i / (samples - 1);
    const total = 1 + pulse * Math.sin(2 * Math.PI * u + phase);
    const base = total * (u * u * (3 - 2 * u));
    const requested = total * Math.min(1, Math.max(0, u + shift * Math.sin(Math.PI * u)));
    return {total, base, requested, value: base};
  });
  function peakStep() {
    return Math.max(...states.slice(1).map((b, i) => {
      const a = states[i], step = b.value - a.value;
      return Math.max(Math.abs(step), Math.abs(b.total - a.total - step));
    }));
  }
  const limit = peakStep();
  for (let pass = 0; pass < passes; pass++) {
    for (let j = 1; j < states.length - 1; j++) {
      const i = pass % 2 ? states.length - j - 1 : j;
      const x = states[i], a = states[i - 1], b = states[i + 1];
      const low = Math.max(0, Math.min(x.base, x.requested), a.value - limit,
        b.value - limit, x.total - a.total + a.value - limit, x.total - b.total + b.value - limit);
      const high = Math.min(x.total, Math.max(x.base, x.requested), a.value + limit,
        b.value + limit, x.total - a.total + a.value + limit, x.total - b.total + b.value + limit);
      if (low <= high) x.value = Math.min(high, Math.max(low, x.requested));
    }
  }
  const step = peakStep();
  const loss = Math.sqrt(states.reduce((s, x) => s + ((x.value - x.requested) / x.total) ** 2, 0) / states.length);
  return {ok: states.every(x => x.value >= 0 && x.value <= x.total) &&
    states[0].value === 0 && states.at(-1).value === states.at(-1).total && step <= limit + 1e-12,
  loss, step, limit, samples};
}

module.exports = {evaluate};
