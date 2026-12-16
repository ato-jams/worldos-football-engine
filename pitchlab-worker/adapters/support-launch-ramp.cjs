'use strict';

// Synthetic one-dimensional unloaded swing with fixed duration and travel.
function launchProgress(u, ramp, cosine) {
  const edge = Math.min(u, 1 - u);
  function integrateStep(t) {
    if (t <= 0) return 0;
    const s = Math.min(t, ramp);
    const width = ramp / Math.PI;
    const position = cosine
      ? s * s / 4 - width * width * (1 - Math.cos(s / width)) / 2
      : s ** 3 / (6 * ramp);
    const tail = t - s;
    return position + ramp * tail / 2 + tail * tail / 2;
  }
  const travel = t => integrateStep(t) - integrateStep(t - (.5 - ramp));
  const half = travel(edge) / (2 * travel(.5));
  return u <= .5 ? half : 1 - half;
}

function evaluate(profile, fixture) {
  const {ramp, cosine} = profile;
  const {samples, distance, maxSpeed, maxAcceleration} = fixture;
  if (!(ramp > 0 && ramp < .25 && (cosine === 0 || cosine === 1))) {
    return {ok: false, loss: 1e9};
  }
  const dt = 1 / 480;
  const positions = Array.from({length: samples + 5}, (_, i) =>
    distance * launchProgress(Math.min(1, Math.max(0, (i - 2) / samples)), ramp, cosine));
  const diff = values => values.slice(1).map((x, i) => (x - values[i]) / dt);
  const velocity = diff(positions);
  const acceleration = diff(velocity);
  const jerk = diff(acceleration);
  const speed = Math.max(...velocity.map(Math.abs));
  const accelerationPeak = Math.max(...acceleration.map(Math.abs));
  const rmsJerk = Math.sqrt(jerk.reduce((s, x) => s + x * x, 0) / jerk.length);
  const ok = positions[0] === 0 && positions.at(-1) === distance
    && velocity.every(v => v >= -1e-10) && speed <= maxSpeed && accelerationPeak <= maxAcceleration;
  return {ok, loss: rmsJerk, speed, accelerationPeak, rmsJerk};
}

module.exports = {launchProgress, evaluate};
