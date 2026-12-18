'use strict';

// Artificial unilateral support with a rapid positive-to-negative force
// change. Compare local force schedules under the same traction budget.
function simulate(profile, fixture) {
  const { mass, mu, drive, brake, left, right, frictionSlope, arm } = fixture;
  const { width, penalty } = profile;
  const dt = 1 / 480;
  const forces = [
    ...Array(left).fill(drive),
    .66 * drive, .20 * drive, -.58 * brake, -.32 * brake,
    ...Array.from({ length: right }, (_, i) => -brake * (.4 + .6 * i / (right - 1))),
  ];
  const contact = forces.map((_, i) => ({
    normal: mass * 9.81 * (1 + frictionSlope * i / forces.length),
    shear: 5 + 8 * i / forces.length,
    lever: arm - .04 * i / forces.length,
  }));
  const result = forces.slice();
  const first = Math.max(0, left + 1 - width);
  const last = Math.min(forces.length - 1, left + 1 + width);
  const support = forces.slice(first, last + 1);
  const minForce = Math.min(...support);
  const maxForce = Math.max(...support);
  const bounds = i => {
    const { normal, shear } = contact[i];
    const maxForward = Math.sqrt(Math.max(0, (.95 * mu * normal) ** 2 - shear ** 2));
    return [Math.max(minForce, -maxForward), Math.min(maxForce, maxForward)];
  };
  for (let pass = 0; width && pass < 32; pass++) {
    for (let j = first + 2; j < last - 1; j++) {
      const i = pass % 2 ? first + last - j : j;
      const [a, b, c] = result.slice(i - 1, i + 2);
      const [amin, amax] = bounds(i - 1);
      const [bmin, bmax] = bounds(i);
      const [cmin, cmax] = bounds(i + 1);
      const lo = Math.max(amin - a, (b - bmax) / 2, cmin - c);
      const hi = Math.min(amax - a, (b - bmin) / 2, cmax - c);
      if (lo > hi) continue;
      const gradient = (4 + penalty) * (a + c) - (6 + 2 * penalty) * b
        - result[i - 2] - result[i + 2];
      const change = Math.max(lo, Math.min(hi, -gradient / (20 + 6 * penalty)));
      result[i - 1] += change;
      result[i] -= 2 * change;
      result[i + 1] += change;
    }
  }
  let impulse = 0, displacement = 0, slew = 0, yawEnergy = 0, yawPeak = 0, traction = 0;
  for (let i = 0; i < result.length; i++) {
    const f = result[i];
    const { normal, shear, lever } = contact[i];
    impulse += (f - forces[i]) * dt;
    displacement += (f - forces[i]) * (result.length - i - .5) * dt ** 2 / mass;
    if (i) slew = Math.max(slew, Math.abs(f - result[i - 1]) / dt);
    const yaw = lever * f + .10 * shear;
    yawEnergy += yaw ** 2;
    yawPeak = Math.max(yawPeak, Math.abs(yaw));
    traction = Math.max(traction, Math.hypot(f, shear) / normal);
  }
  return { impulse, displacement, slew, yawPeak, traction, rmsYaw: Math.sqrt(yawEnergy / result.length),
    drive: Math.max(...result), brake: -Math.min(...result), first: result[0], last: result.at(-1) };
}

function evaluate(profile, fixture) {
  const base = simulate({ width: 0, penalty: 0 }, fixture);
  const run = simulate(profile, fixture);
  const ok = Object.values(run).every(Number.isFinite) &&
    Math.abs(run.impulse) < 1e-9 && Math.abs(run.displacement) < 1e-10 &&
    run.first === base.first && run.last === base.last && run.traction <= .95 * fixture.mu &&
    ['drive', 'brake', 'yawPeak', 'rmsYaw', 'traction'].every(key => run[key] <= base[key] + 1e-9);
  return { ...run, loss: run.slew, ok };
}

module.exports = { evaluate };
