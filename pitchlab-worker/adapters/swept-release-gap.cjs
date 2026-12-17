'use strict';

// gap(s) = chord(s) - normalizedCurvature * s(1-s)/2, s in [0, 1].
function minimum(start, end, normalizedCurvature) {
  if (normalizedCurvature <= 0) return Math.min(start, end);
  const vertex = Math.max(0, Math.min(1, .5 - (end - start) / normalizedCurvature));
  return start + (end - start) * vertex - normalizedCurvature * vertex * (1 - vertex) / 2;
}

function evaluate(profile, fixture) {
  const { seconds, bound, intervals } = fixture;
  if (!Number.isFinite(seconds) || seconds <= 0 || !Number.isFinite(bound) || bound < 0
    || !Array.isArray(intervals) || intervals.length === 0) throw new RangeError('invalid fixture');
  const { method, clearance } = profile;
  if (![0, 1, 2].includes(method) || !Number.isFinite(clearance) || clearance < 0) {
    throw new RangeError('invalid clearance profile');
  }

  let missed = 0;
  let overlapsAccepted = 0;
  let released = 0;
  const normalizedBound = bound * seconds ** 2;
  for (const [start, end, acceleration] of intervals) {
    if (![start, end, acceleration].every(Number.isFinite) || Math.abs(acceleration) > bound) {
      throw new RangeError('fixture exceeds curvature bound');
    }
    const nearEndpoint = Math.min(start, end);
    let lowerGap = nearEndpoint;
    if (method === 1) lowerGap -= normalizedBound / 8;
    if (method === 2) lowerGap = minimum(start, end, normalizedBound);
    const accepted = lowerGap > clearance;
    const separated = minimum(start, end, acceleration * seconds ** 2) > 0;
    if (accepted) released++;
    if (accepted && !separated) overlapsAccepted++;
    if (!accepted && separated) missed++;
  }
  return {ok: overlapsAccepted === 0, loss: missed / intervals.length, overlapsAccepted, released};
}
module.exports = {evaluate, minimum};
