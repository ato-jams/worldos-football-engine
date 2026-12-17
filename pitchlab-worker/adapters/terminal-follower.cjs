'use strict';

// Independent synthetic tracker: one horizontal coordinate, prescribed
// normal load and support transfer. All fixtures are generated, not observations.
function simulate(profile, f) {
  const {driveCap, recoveryGain, driveSlew = Infinity} = profile;
  if (!Number.isFinite(driveCap) || driveCap <= 0 || !Number.isFinite(recoveryGain) || recoveryGain < 0 || recoveryGain > 30 || !(driveSlew > 0)) {
    throw new RangeError('invalid forward acceleration cap or recovery gain');
  }
  const {samples, duration, distance, entrySpeed, overshoot, lateralArm, transferStart, transferEnd, mu} = f;
  const dt = duration / (samples - 1);
  const mass = 75;
  const clamp = (x, lo, hi) => Math.max(lo, Math.min(hi, x));
  const planned = Array.from({length:samples}, (_,k) => {
    const u = k / (samples - 1);
    const q = clamp(u / 0.4, 0, 1);
    return distance * u**3 * (10 - 15*u + 6*u*u)
      + duration * entrySpeed * (u - 6*u**3 + 8*u**4 - 3*u**5)
      + overshoot * 64 * q**3 * (1-q)**3;
  });
  let x = 0, v = entrySpeed;
  let drive = 0, brake = 0, yawPeak = 0, yawSquared = 0, jerkPeak = 0, positiveRiseRate = 0, oldForce = 0, ok = true;
  for (let k = 1; k < planned.length; k++) {
    const next = Math.min(k+1, samples-1);
    const feed = (planned[next]-planned[k-1])/((next-k+1)*dt);
    const u = k/(samples-1);
    const taper = clamp((1-u)/0.2, 0, 1);
    const target = (feed + recoveryGain*(planned[k]-x-v*dt)) * taper*taper*(3-2*taper);
    const request = (target-v)/dt;
    const risingLimit = Math.max(oldForce/mass, 0) + driveSlew*dt;
    const a = clamp(request, -mu*9.81, Math.min(mu*9.81, driveCap, risingLimit));
    const nextV = v + a*dt;
    x += (v+nextV)*dt/2;
    v = nextV;
    const force = mass*a;
    const transfer = clamp((u-transferStart)/(transferEnd-transferStart),0,1);
    const yaw = -lateralArm*(1-transfer*transfer*(3-2*transfer))*force;
    drive = Math.max(drive, force);
    brake = Math.max(brake, -force);
    yawPeak = Math.max(yawPeak, Math.abs(yaw));
    yawSquared += yaw*yaw;
    jerkPeak = Math.max(jerkPeak, Math.abs(force-oldForce)/dt);
    positiveRiseRate = Math.max(positiveRiseRate, (Math.max(0,force)-Math.max(0,oldForce))/dt);
    oldForce = force;
    ok &&= Number.isFinite(x) && v >= -1e-8 && Math.abs(a) <= mu*9.81+1e-8;
  }
  return {ok,drive,brake,yawPeak,yawRms:Math.sqrt(yawSquared/(samples-1)),endError:Math.abs(x-distance),endSpeed:Math.abs(v),jerkPeak,positiveRiseRate};
}

function evaluate(profile, fixture) {
  const baseline = simulate({driveCap:100, recoveryGain:16}, fixture);
  const trial = simulate(profile,fixture);
  // Compare individual tradeoffs to a fixed independent reference. The
  // tolerance is numerical, not a human physiological limit.
  const eps = 1e-7;
  const ok = trial.ok && trial.endError <= baseline.endError+0.002
    && trial.endSpeed <= baseline.endSpeed+0.001
    && trial.brake <= baseline.brake+eps
    && trial.yawPeak <= baseline.yawPeak+eps
    && trial.yawRms <= baseline.yawRms+eps;
  return {...trial,ok,loss:trial.drive};
}
module.exports = {evaluate,simulate};
