'use strict';

// Scalar trajectory along a horizontal axis. Corrections are in m/s²,
// time is in seconds, and the discrete update uses the new velocity.
function integrate(acceleration, dt, initialVelocity) {
  let position = 0;
  let velocity = initialVelocity;
  let maxSpeed = Math.abs(velocity);
  for (const a of acceleration) {
    velocity += a * dt;
    position += velocity * dt;
    maxSpeed = Math.max(maxSpeed, Math.abs(velocity));
  }
  return { position, velocity, maxSpeed };
}

function redistribute(acceleration, strength, balance) {
  const correction = acceleration.slice(2, -2).map((value, i) => {
    const j = i + 2;
    return strength * ((acceleration[j - 1] + acceleration[j + 1]) / 2 - value);
  });
  if (balance) {
    // Removing the constant and linear projections preserves both
    // the impulse sum and its first discrete time moment.
    const center = (correction.length - 1) / 2;
    const mean = correction.reduce((sum, x) => sum + x, 0) / correction.length;
    const moment = correction.reduce((sum, x, i) => sum + (i - center) * x, 0);
    const timeEnergy = correction.reduce((sum, _, i) => sum + (i - center) ** 2, 0);
    correction.forEach((x, i) => { correction[i] = x - mean - (i - center) * moment / timeEnergy; });
  }
  return acceleration.map((a, i) => i >= 2 && i < acceleration.length - 2 ? a + correction[i - 2] : a);
}

function metrics(a, dt, velocity) {
  const endpoint = integrate(a, dt, velocity);
  const peakAcceleration = Math.max(...a.map(Math.abs));
  const jerkEnergy = a.slice(1).reduce((sum, x, i) => sum + ((x - a[i]) / dt) ** 2, 0);
  return { ...endpoint, peakAcceleration, jerkEnergy };
}

function evaluate(profile, fixture) {
  const { strength, balance } = profile;
  const { acceleration, hz, initialVelocity } = fixture;
  if (!Number.isFinite(strength) || strength < 0 || strength > 0.75 ||
      ![0, 1, 2].includes(balance) || !Array.isArray(acceleration) ||
      acceleration.length < 7 || !acceleration.every(Number.isFinite) ||
      !Number.isFinite(initialVelocity) || !Number.isFinite(hz) || hz <= 0) {
    return { ok: false, loss: Number.MAX_VALUE, reason: 'invalid input' };
  }
  const dt = 1 / hz;
  const base = metrics(acceleration, dt, initialVelocity);
  let adjusted = redistribute(acceleration, strength, balance);
  let m = metrics(adjusted, dt, initialVelocity);
  const fellBack = balance === 2 && (m.maxSpeed > base.maxSpeed + 1e-10 ||
    m.jerkEnergy > base.jerkEnergy + 1e-8 || m.peakAcceleration > base.peakAcceleration + 1e-10);
  if (fellBack) {
    adjusted = acceleration;
    m = base;
  }
  const endpointPositionError = Math.abs(m.position - base.position);
  const endpointVelocityError = Math.abs(m.velocity - base.velocity);
  const protectedSamples = [0, 1, acceleration.length - 2, acceleration.length - 1];
  const ok = endpointPositionError < 1e-10 && endpointVelocityError < 1e-10 &&
    m.peakAcceleration <= base.peakAcceleration + 1e-10 &&
    m.jerkEnergy <= base.jerkEnergy + 1e-8 &&
    m.maxSpeed <= base.maxSpeed + 1e-10 &&
    protectedSamples.every(i => adjusted[i] === acceleration[i]);
  return { ok, loss: m.peakAcceleration, ...m, fellBack, endpointPositionError, endpointVelocityError };
}
module.exports = { evaluate, redistribute };
