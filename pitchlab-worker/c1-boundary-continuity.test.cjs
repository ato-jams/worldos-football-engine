'use strict';
const {test}=require('node:test'),assert=require('node:assert/strict');
const A=require('./adapters/c1-boundary-continuity.cjs'),F=require('./fixtures/c1-boundary-continuity.cjs');
const {task,materialize}=F,profile=p=>({...task.baseline,...p}),best=profile(task.candidates[4]),all=[...task.training,...task.holdout];

test('task manifest agrees with fixture when active',()=>{
 const live=require('./task.json');
 if(live.id===task.id) assert.deepEqual(live,task);
});
test('full C1 contract matches oracle on train and holdout',()=>{for(const r of all){const x=A.evaluate(best,r);assert.equal(x.loss,0,`${r.id}:${x.loss}:${x.parity}`);assert.ok(x.ok&&x.parity);}});
test('complete profile is uniquely lossless and each protection is necessary',()=>{const sums=[task.baseline,...task.candidates.map(profile)].map(p=>all.reduce((s,r)=>s+A.evaluate(p,r).loss,0));assert.equal(sums[5],0,sums);for(let i=0;i<5;i++)assert.ok(sums[i]>0,sums);for(const k of Object.keys(best)){const p={...best,[k]:0},loss=all.reduce((s,r)=>s+A.evaluate(p,r).loss,0);assert.ok(loss>0,`${k}:${loss}`);}});
test('accepted trajectories start at exact live linear and angular state',()=>{for(const r of all.slice(0,14)){const f=materialize(r),x=A.execute(best,f),leg=f.state.owner.leg,s=f.state.contact.shoes[leg],z=x.state.plan.samples[0];assert.equal(x.row.status,'accepted',r.id);assert.deepEqual(z.p,s.p);assert.deepEqual(z.v,s.v);assert.equal(z.yaw,s.yaw);assert.equal(z.omega,s.omega);}});
test('endpoint reaches requested contact state',()=>{for(const r of all.slice(0,14)){const f=materialize(r),x=A.execute(best,f),z=x.state.plan.samples[2],q=f.proposal;assert.deepEqual(z.p,q.contactP);assert.deepEqual(z.v,q.contactV);assert.ok(Math.abs(z.yaw-q.contactYaw)<1e-10);assert.ok(Math.abs(z.omega-q.contactOmega)<1e-10);}});
test('finite budget shortage does not plan, debit or mutate',()=>{for(const r of [task.training[14],task.holdout[14]]){const f=materialize(r),before=structuredClone(f.state),x=A.execute(best,f);assert.equal(x.row.status,'unknown-budget');assert.equal(x.row.plannerCalls,0);assert.deepEqual(x.state,before);}});
test('owner mismatch is unknown capability without planning',()=>{for(const r of [task.training[15],task.holdout[15]]){const f=materialize(r),before=structuredClone(f.state),x=A.execute(best,f);assert.equal(x.row.status,'unknown-capability');assert.equal(x.row.plannerCalls,0);assert.deepEqual(x.state,before);}});
test('mirror and rigid transforms are canonical byte-equivalent',()=>{for(const r of all){const xs=Array.from({length:4},(_,v)=>A.canonical(A.execute(best,materialize(r,v)),v));assert.deepEqual(xs,Array(4).fill(xs[0]),r.id);}});
test('results are deterministic and inputs immutable',()=>{for(const r of all){const before=structuredClone(r),a=A.evaluate(best,r),b=A.evaluate(best,r);assert.deepEqual(a,b);assert.deepEqual(r,before);}});
test('evidence is public synthetic only',()=>{assert.equal(task.training.length,16);assert.equal(task.holdout.length,16);assert.equal(task.candidates.length,5);assert.match(task.evidence,/No game source/);assert.match(task.evidence,/human-feasibility/);});
