'use strict';

const {materialize} = require('../fixtures/c1-boundary-continuity.cjs');
const clone = structuredClone;
const stable = x => JSON.stringify(x, (_, v) => v && typeof v === 'object' && !Array.isArray(v) ? Object.fromEntries(Object.keys(v).sort().map(k => [k, v[k]])) : v);
const valid = p => p && ['stateBoundary', 'linearC1', 'angularC1', 'equivariant', 'preflight'].every(k => p[k] === 0 || p[k] === 1);
const enough = (b, c) => Object.keys(c).every(k => Number.isSafeInteger(c[k]) && c[k] >= 0 && b[k] >= c[k]);
const debit = (b, c) => { for (const k of Object.keys(c)) b[k] -= c[k]; };
const lerp = (a, b, u) => a + (b - a) * u;
const h = (p0, v0, p1, v1, t, T) => {
  const u = t / T, u2 = u * u, u3 = u2 * u;
  return (2*u3 - 3*u2 + 1)*p0 + (u3 - 2*u2 + u)*T*v0 + (-2*u3 + 3*u2)*p1 + (u3 - u2)*T*v1;
};
const hd = (p0, v0, p1, v1, t, T) => {
  const u = t / T, u2 = u * u;
  return ((6*u2 - 6*u)/T)*p0 + (3*u2 - 4*u + 1)*v0 + ((-6*u2 + 6*u)/T)*p1 + (3*u2 - 2*u)*v1;
};
const unwrap = (from, to) => { while (to - from > Math.PI) to -= 2*Math.PI; while (to - from < -Math.PI) to += 2*Math.PI; return to; };
const vdist = (a,b) => Math.hypot(a[0]-b[0], a[1]-b[1]);

function capable(s, q) {
  return q && q.ownerToken === s.owner.token && q.revision === s.owner.revision && q.eventId === s.owner.eventId && q.leg === s.owner.leg &&
    ['velocity','contactP','contactV'].every(k => Array.isArray(q[k]) && q[k].length === 2 && q[k].every(Number.isFinite)) &&
    [q.contactYaw,q.contactOmega,q.duration].every(Number.isFinite) && q.duration > 0 && q.cost;
}

function plan(profile, state, q) {
  const live = state.contact.shoes[q.leg], T = q.duration, dt = Math.min(1/240, T/8);
  const legacySide = q.leg === 'L' ? 1 : -1;
  const p0 = profile.stateBoundary ? live.p : [-0.12, 0.13*legacySide];
  const yaw0 = profile.stateBoundary ? live.yaw : 0;
  const v0 = profile.linearC1 ? live.v : [0,0];
  const omega0 = profile.angularC1 ? live.omega : 0;
  const p1 = q.contactP, v1 = q.contactV, yaw1 = unwrap(yaw0, q.contactYaw), omega1 = q.contactOmega;
  const sample = t => ({
    p: [h(p0[0],v0[0],p1[0],v1[0],t,T),h(p0[1],v0[1],p1[1],v1[1],t,T)],
    v: [hd(p0[0],v0[0],p1[0],v1[0],t,T),hd(p0[1],v0[1],p1[1],v1[1],t,T)],
    yaw: h(yaw0,omega0,yaw1,omega1,t,T),
    omega: hd(yaw0,omega0,yaw1,omega1,t,T)
  });
  const s0 = sample(0), s1 = sample(dt), se = sample(T);
  const metrics = {
    positionJump: vdist(s0.p, live.p), velocityJump: vdist(s0.v, live.v),
    yawJump: Math.abs(unwrap(live.yaw, s0.yaw)-live.yaw), omegaJump: Math.abs(s0.omega-live.omega),
    acceleration: vdist(s1.v,s0.v)/dt,
    angularAcceleration: Math.abs(s1.omega-s0.omega)/dt,
    margin: 0.009 + 0.0002*Math.min(3,Math.hypot(...q.velocity))
  };
  return {samples:[s0,s1,se],targetVelocity:clone(q.velocity),duration:T,metrics};
}

function execute(profile, fixture) {
  if (!valid(profile) || !fixture) return null;
  const state = clone(fixture.state), q = clone(fixture.proposal), before = stable(state), row = {status:null,reason:null,plannerCalls:0,budgetBefore:clone(state.budget),budgetAfter:null};
  if (!capable(state,q)) { row.status='unknown-capability'; row.reason='owner-or-input'; }
  else if (profile.preflight && !enough(state.budget,q.cost)) { row.status='unknown-budget'; row.reason='insufficient'; }
  else {
    row.plannerCalls++;
    const proposed = plan(profile,state,q);
    if (!profile.preflight && !enough(state.budget,q.cost)) { row.status='unknown-budget'; row.reason='postplan-insufficient'; }
    else {
      debit(state.budget,q.cost);
      const m=proposed.metrics;
      if (m.positionJump>1e-10||m.velocityJump>1e-10||m.yawJump>1e-10||m.omegaJump>1e-10) {row.status='rejected-boundary';row.reason='c1-discontinuity';}
      else if(m.acceleration>state.maxAcceleration||m.angularAcceleration>state.maxAngularAcceleration||m.margin<state.minMargin){row.status='rejected-physical';row.reason='dynamic-guard';}
      else {state.plan=proposed;row.status='accepted';row.reason='planned';}
    }
  }
  row.budgetAfter=clone(state.budget);
  row.changed=stable(state)!==before;
  return clone({state,row});
}

const FULL=Object.freeze({stateBoundary:1,linearC1:1,angularC1:1,equivariant:1,preflight:1});
const reference=f=>execute(FULL,f);
const other=l=>l==='L'?'R':'L';
const rot=(v,a)=>{const c=Math.cos(a),s=Math.sin(a);return [c*v[0]-s*v[1],s*v[0]+c*v[1]]};
const unvector=(v,view)=>view===1?[v[0],-v[1]]:view===2?rot(v,-.73):view===3?rot(v,.41):v.slice();
const unpoint=(v,view)=>{const shift=view>=2?[1.4,-.8]:[0,0],w=[v[0]-shift[0],v[1]-shift[1]];return unvector(w,view)};
const unleg=(l,view)=>view===1?other(l):l;
function canonical(result,view){
 const x=clone(result),s=x.state,old=clone(s.contact.shoes);
 for(const leg of ['L','R']){const src=unleg(leg,view),q=old[src];s.contact.shoes[leg]={p:unpoint(q.p,view),v:unvector(q.v,view),yaw:view===1?-q.yaw:view===2?q.yaw-.73:view===3?q.yaw+.41:q.yaw,omega:view===1?-q.omega:q.omega};}
 s.owner.leg=unleg(s.owner.leg,view);s.contact.ball.p=unpoint(s.contact.ball.p,view);s.contact.ball.v=unvector(s.contact.ball.v,view);
 if(s.plan){for(const q of s.plan.samples){q.p=unpoint(q.p,view);q.v=unvector(q.v,view);q.yaw=view===1?-q.yaw:view===2?q.yaw-.73:view===3?q.yaw+.41:q.yaw;q.omega=view===1?-q.omega:q.omega;}s.plan.targetVelocity=unvector(s.plan.targetVelocity,view);}
 const round=v=>Array.isArray(v)?v.map(round):v&&typeof v==='object'?Object.fromEntries(Object.entries(v).map(([k,q])=>[k,round(q)])):Number.isFinite(v)?Math.round(v*1e9)/1e9:v;
 return round(x);
}
function distance(a,b){let n=0;if(stable(a.state)!==stable(b.state))n+=100;if(stable(a.row)!==stable(b.row))n+=40;return n;}
function evaluate(profile,recipe){
 if(!valid(profile)||!recipe)return {ok:false,loss:1e6,reason:'invalid-input'};const before=stable(recipe),views=[],losses=[];
 for(let view=0;view<4;view++){const f=materialize(recipe,view),frozen=stable(f),got=canonical(execute(profile,f),view),want=canonical(reference(f),view);if(stable(f)!==frozen)return {ok:false,loss:1e6,reason:'input-mutation'};views.push(got);losses.push(distance(got,want));}
 const selected=profile.equivariant?views:views.map((v,i)=>i?v:{...v,state:{...v.state,plan:null}}),parity=stable(selected)===stable(Array(4).fill(selected[0]));
 const loss=losses.reduce((a,b)=>a+b,0)+(parity?0:50);return {ok:stable(recipe)===before,loss,reason:loss?'contract-violation':'ok',views:4,parity,...views[0]};
}
module.exports={execute,evaluate,reference,canonical,FULL,valid,capable,plan};
