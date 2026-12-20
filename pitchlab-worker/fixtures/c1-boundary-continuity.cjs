'use strict';

const clone = structuredClone;
const other = leg => leg === 'L' ? 'R' : 'L';
const rot = (v, a) => {
  const c = Math.cos(a), s = Math.sin(a);
  return [c * v[0] - s * v[1], s * v[0] + c * v[1]];
};

function recipe(split, index) {
  const seed = (split === 'train' ? 41081 : 91009) + index * 7919;
  return {id: `${split}-${String(index + 1).padStart(2, '0')}`, split, index, seed};
}

function initial(r) {
  const leg = r.index % 2 ? 'L' : 'R';
  const q = ((r.seed % 31) - 15) * 0.001;
  const side = leg === 'L' ? 1 : -1;
  return {
    owner: {token: 'goal-a', revision: 7, eventId: 'impact-c1', leg},
    budget: {candidate: 0, shadow: 0, mesh: 0},
    contact: {
      shoes: {
        L: {p: [-0.16 + q, 0.14 - q], v: [0.18 + q, -0.07], yaw: 0.18, omega: -0.42},
        R: {p: [-0.16 + q, -0.14 + q], v: [0.18 + q, 0.07], yaw: -0.18, omega: 0.42}
      },
      ball: {p: [0.31 + q, -0.04 * side], v: [0.44, 0.13 * side]}
    },
    plan: null,
    maxAcceleration: 350,
    maxAngularAcceleration: 150,
    minMargin: 0.008
  };
}

function target(r, leg) {
  const a = -1.1 + (r.index + (r.seed % 17) / 17) * 2.2 / 15;
  const speed = 0.25 + ((r.seed >>> 3) % 13) * 0.17;
  const side = leg === 'L' ? 1 : -1;
  return {
    velocity: [Math.cos(a) * speed, Math.sin(a) * speed],
    contactP: [0.22 + 0.015 * Math.cos(a), side * (0.08 + 0.02 * Math.sin(a))],
    contactV: [0.31 + 0.02 * speed, side * 0.09],
    contactYaw: side * (0.24 + 0.12 * Math.sin(a)),
    contactOmega: side * (0.32 + 0.06 * speed),
    duration: 0.24 + (r.index % 5) * 0.035
  };
}

function proposal(r, state) {
  const goal = target(r, state.owner.leg);
  return {
    id: `c1-${r.split}-${r.index}`,
    ownerToken: 'goal-a', revision: 7, eventId: 'impact-c1', leg: state.owner.leg,
    ...goal,
    cost: {candidate: 3, shadow: 5, mesh: 2}
  };
}

function materialize(r, view = 0) {
  if (!r || !['train', 'holdout'].includes(r.split) || !Number.isInteger(r.index) || r.index < 0 || r.index >= 16) return null;
  const state = initial(r), p = proposal(r, state);
  if (r.index === 14) state.budget = {candidate: 2, shadow: 5, mesh: 2};
  else state.budget = {candidate: 3, shadow: 5, mesh: 2};
  if (r.index === 15) p.ownerToken = 'goal-b';
  const data = {id: r.id, split: r.split, index: r.index, seed: r.seed, view, state, proposal: p};
  if (view === 0) return data;
  const x = clone(data), mirror = view === 1, angle = view === 2 ? 0.73 : view === 3 ? -0.41 : 0;
  const shift = view >= 2 ? [1.4, -0.8] : [0, 0];
  const mapVector = v => mirror ? [v[0], -v[1]] : rot(v, angle);
  const mapPoint = v => { const w = mapVector(v); return [w[0] + shift[0], w[1] + shift[1]]; };
  const mapLeg = l => mirror ? other(l) : l;
  const old = clone(x.state.contact.shoes);
  for (const leg of ['L', 'R']) {
    const dst = mapLeg(leg), s = old[leg];
    x.state.contact.shoes[dst] = {p: mapPoint(s.p), v: mapVector(s.v), yaw: mirror ? -s.yaw : s.yaw + angle, omega: mirror ? -s.omega : s.omega};
  }
  x.state.contact.ball.p = mapPoint(x.state.contact.ball.p);
  x.state.contact.ball.v = mapVector(x.state.contact.ball.v);
  x.state.owner.leg = mapLeg(x.state.owner.leg);
  x.proposal.leg = mapLeg(x.proposal.leg);
  x.proposal.velocity = mapVector(x.proposal.velocity);
  x.proposal.contactP = mapPoint(x.proposal.contactP);
  x.proposal.contactV = mapVector(x.proposal.contactV);
  x.proposal.contactYaw = mirror ? -x.proposal.contactYaw : x.proposal.contactYaw + angle;
  x.proposal.contactOmega = mirror ? -x.proposal.contactOmega : x.proposal.contactOmega;
  return x;
}

const baseline = {stateBoundary: 0, linearC1: 0, angularC1: 0, equivariant: 0, preflight: 0};
const candidates = [
  {stateBoundary: 1, linearC1: 0, angularC1: 0, equivariant: 0, preflight: 0},
  {stateBoundary: 1, linearC1: 1, angularC1: 0, equivariant: 0, preflight: 0},
  {stateBoundary: 1, linearC1: 1, angularC1: 1, equivariant: 0, preflight: 0},
  {stateBoundary: 1, linearC1: 1, angularC1: 1, equivariant: 1, preflight: 0},
  {stateBoundary: 1, linearC1: 1, angularC1: 1, equivariant: 1, preflight: 1}
];
const training = Array.from({length: 16}, (_, i) => recipe('train', i));
const holdout = Array.from({length: 16}, (_, i) => recipe('holdout', i));
const task = {
  id: 'synthetic-c1-boundary-continuity',
  adapter: 'adapters/c1-boundary-continuity.cjs',
  evidence: 'Public artificial planar shoe boundary interpolation. It checks live position, linear velocity, orientation and angular velocity continuity, mirror/rigid equivariance, deterministic replay and exact finite-budget preflight. No game source, Sites/archive records, human measurements, technique labels or human-feasibility claim.',
  baseline, training, holdout, candidates, batchSize: 5, matrixShards: 5,
  minImprovement: 0.001, maxHoldoutRegression: 0
};

module.exports = {task, materialize};
