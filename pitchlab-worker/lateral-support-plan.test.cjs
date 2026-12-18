'use strict';
const test=require('node:test'),assert=require('node:assert/strict');
const {evaluate}=require('./adapters/lateral-support-plan.cjs');
const fixtures=[{"id": "short", "duration": 0.66, "steps": 241, "mass": 67, "mu": 0.76, "distance": 0.38, "entrySpeed": 1.06, "lateral": 0.044, "entryLateral": 0.12, "plantX": 0.22, "plantY": 0.25, "transfer": 0.69, "overlap": 0.16}, {"id": "long", "duration": 0.78, "steps": 317, "mass": 83, "mu": 0.72, "distance": 0.48, "entrySpeed": 1.17, "lateral": 0.047, "entryLateral": 0.1, "plantX": 0.27, "plantY": 0.21, "transfer": 0.63, "overlap": 0.24}, {"id": "middle", "duration": 0.71, "steps": 273, "mass": 76, "mu": 0.69, "distance": 0.43, "entrySpeed": 1.12, "lateral": 0.052, "entryLateral": 0.13, "plantX": 0.23, "plantY": 0.24, "transfer": 0.66, "overlap": 0.2}, {"id": "hold-compact", "duration": 0.62, "steps": 257, "mass": 72, "mu": 0.68, "distance": 0.35, "entrySpeed": 1.02, "lateral": 0.038, "entryLateral": 0.11, "plantX": 0.2, "plantY": 0.23, "transfer": 0.73, "overlap": 0.19}, {"id": "hold-long", "duration": 0.81, "steps": 347, "mass": 88, "mu": 0.74, "distance": 0.5, "entrySpeed": 1.21, "lateral": 0.061, "entryLateral": 0.14, "plantX": 0.3, "plantY": 0.22, "transfer": 0.6, "overlap": 0.25}];
const candidates=[{"step": 0.0005}, {"step": 0.001}, {"step": 0.002}, {"step": 0.004}, {"step": 0.008}];
test('deterministic lateral support planning preserves endpoint and hard guards',()=>{
 for(const f of fixtures){
  const b=evaluate({step:0},f);
  assert.ok(b.ok);
  for(const p of candidates){
   const a=evaluate(p,f);
   assert.deepEqual(a,evaluate(p,f));
   assert.ok(a.ok);
   for(const k of ['peak','rms','lateralSpeed','lateralForce','friction','forceX','endpoint'])assert.ok(a[k]<=b[k]+1e-9,k);
  }
 }
});
test('invalid profile rejected',()=>assert.throws(()=>evaluate({step:-1},fixtures[0])));
