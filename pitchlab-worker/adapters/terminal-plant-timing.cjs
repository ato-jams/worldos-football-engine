'use strict';

// Artificial swing and support model. No recorded movement, forces or
// PitchLab production code are needed to evaluate these fixtures.
const clamp01 = x => Math.max(0, Math.min(1, x));
const smooth = x => x * x * x * (10 - 15 * x + 6 * x * x);

function simulate(fixture, leadTicks, rampFraction) {
  const { swingTicks, frames, dt, travel, mass, mu, braking, transferTicks, leftY, rightY } = fixture;
  const landing = swingTicks - leadTicks;
  if (!Number.isInteger(leadTicks) || leadTicks < 0 || landing < 20 ||
      landing + transferTicks >= frames || rampFraction < 0 || rampFraction >= 0.25) {
    throw new RangeError('unsupported landing or swing ramp');
  }
  let position = 0;
  let velocity = 0;
  const positions = [0];
  for (let i = 0; i < landing; i++) {
    const phase = (i + 0.5) / landing;
    if (!rampFraction) {
      positions.push(smooth((i + 1) / landing));
      continue;
    }
    const edge = Math.min(phase, 1 - phase);
    const acceleration = Math.min(1, edge / rampFraction, (0.5 - edge) / rampFraction) *
      (phase < 0.5 ? 1 : -1);
    position += velocity + 0.5 * acceleration;
    velocity += acceleration;
    positions.push(position);
  }
  const endpoint = positions.at(-1);
  assertFinite(endpoint, 'endpoint');
  const swing = positions.map(x => travel * x / endpoint);
  let acceleration = 0;
  for (let i = 1; i < swing.length; i++) {
    const next = swing[Math.min(i + 1, landing)];
    acceleration = Math.max(acceleration, Math.abs(next - 2 * swing[i] + swing[i - 1]) / dt ** 2);
  }
  acceleration = Math.max(acceleration, Math.abs(swing[1]) / dt ** 2);
  let yawPeak = 0;
  let sumSquares = 0;
  let transferSlew = 0;
  let previousLoad = 0;
  for (let i = 0; i < frames; i++) {
    const rightShare = 0.5 * smooth(clamp01((i - landing) / transferTicks));
    const brake = braking * smooth(clamp01(i / 28)) * (1 - smooth(clamp01((i - swingTicks) / 65)));
    const yaw = brake * (leftY * (1 - rightShare) + rightY * rightShare);
    const load = mass * 9.81 * rightShare;
    transferSlew = Math.max(transferSlew, Math.abs(load - previousLoad) / dt);
    previousLoad = load;
    yawPeak = Math.max(yawPeak, Math.abs(yaw));
    sumSquares += yaw ** 2;
  }
  const yawRms = Math.sqrt(sumSquares / frames);
  const traction = braking / (mass * 9.81);
  return {ok: traction <= mu && Math.abs(swing.at(-1) - travel) < 1e-8,
    loss: yawRms, acceleration, yawPeak, transferSlew, traction, landing};
}

function assertFinite(value, quantity) {
  if (!Number.isFinite(value) || value <= 0) throw new RangeError(quantity);
}

function evaluate(profile, fixture) {
  const baseline = simulate(fixture, 0, 0);
  const trial = simulate(fixture, profile.leadTicks, profile.rampFraction);
  const guards = ['acceleration', 'yawPeak', 'transferSlew', 'traction'];
  return {...trial, ok: baseline.ok && trial.ok && guards.every(key => trial[key] <= baseline[key] + 1e-6)};
}

module.exports = {evaluate};
