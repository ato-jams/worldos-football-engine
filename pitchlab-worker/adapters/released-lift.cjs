'use strict';

// Synthetic release from a planted shoe with the ground-fitted yaw fixed.
// Positions are in m, with a 480 Hz external grid.
function evaluate(profile, fixture) {
  const { window, lift, translation = 0 } = profile;
  const { frames, length, lateral, height, rotation, toe, heel } = fixture;
  const dt = 1 / 480;
  if (!(window > 0 && window <= 1 && lift >= 0 && lift <= .01 && translation >= 0 && translation <= 3)) {
    return { ok: false, loss: 1e9 };
  }
  const smooth = t => t ** 3 * (10 + t * (-15 + 6 * t));
  function sample(i, amplitude) {
    const t = Math.max(0, Math.min(1, i / frames));
    const slide = smooth(t);
    const heading = rotation * smooth(Math.min(1, t * 1.22));
    const a = Math.max(0, Math.min(1, t / window));
    const releaseOffset = amplitude * 64 * a ** 3 * (1 - a) ** 3;
    const z = height * 64 * t ** 3 * (1 - t) ** 3 + releaseOffset;
    const signedLateral = Math.sign(lateral) * releaseOffset * translation;
    const centre = [length * slide + releaseOffset * translation, lateral * slide + signedLateral, z];
    const point = distance => [
      centre[0] + distance * Math.cos(heading),
      centre[1] + distance * Math.sin(heading),
      z,
    ];
    return [centre, point(toe), point(-heel)];
  }
  function measure(amplitude) {
    const points = Array.from({ length: frames + 5 }, (_, j) => sample(j - 2, amplitude));
    const speed = [0, 0, 0], acceleration = [0, 0, 0], jerkEnergy = [0, 0, 0], accelerationEnergy = [0, 0, 0];
    let floor = Infinity;
    let previousVelocity, previousAcceleration;
    const difference = (a, b) => a.map((p, j) => p.map((x, axis) => (x - b[j][axis]) / dt));
    for (let i = 0; i < points.length; i++) {
      floor = Math.min(floor, ...points[i].map(p => p[2]));
      if (i === 0) continue;
      const velocity = difference(points[i], points[i - 1]);
      velocity.forEach((v, j) => { speed[j] = Math.max(speed[j], Math.hypot(...v)); });
      if (previousVelocity) {
        const acc = difference(velocity, previousVelocity);
        acc.forEach((v, j) => {
          const magnitude = Math.hypot(...v);
          acceleration[j] = Math.max(acceleration[j], magnitude);
          accelerationEnergy[j] += magnitude ** 2;
        });
        if (previousAcceleration) {
          difference(acc, previousAcceleration).forEach((v, j) => { jerkEnergy[j] += Math.hypot(...v) ** 2; });
        }
        previousAcceleration = acc;
      }
      previousVelocity = velocity;
    }
    return { speed, acceleration, accelerationEnergy, jerkEnergy, floor };
  }
  const before = measure(0), after = measure(lift);
  const within = key => after[key].every((v, i) => v <= before[key][i] + 1e-8);
  const ok = after.floor >= 0 && within('speed') && within('acceleration') &&
    within('accelerationEnergy') && within('jerkEnergy') &&
    JSON.stringify(sample(0, 0)) === JSON.stringify(sample(0, lift)) &&
    JSON.stringify(sample(frames, 0)) === JSON.stringify(sample(frames, lift));
  return { ok, loss: after.acceleration[1], ...after };
}
module.exports = { evaluate };
