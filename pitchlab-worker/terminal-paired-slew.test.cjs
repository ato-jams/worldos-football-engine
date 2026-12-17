'use strict';
const test=require('node:test');
const assert=require('node:assert/strict');
const {evaluate,simulate,reference}=require('./adapters/terminal-paired-slew.cjs');
const fixtures=[
 {samples:219,duration:.61,distance:.39,entrySpeed:.92,overshoot:.009,lateralArm:.19,transferStart:.51,transferEnd:.86,mu:.63,mass:69},
 {samples:331,duration:.76,distance:.51,entrySpeed:1.08,overshoot:.015,lateralArm:.14,transferStart:.66,transferEnd:.95,mu:.70,mass:86}
];
const candidates=[{rise:90,release:350,earlyGain:4,lateGain:24,transition:.40},{rise:160,release:700,earlyGain:9,lateGain:28,transition:.55}];
test('paired-slew baseline is deterministic and physically bounded',()=>{
 for(const f of fixtures){
  const a=evaluate(reference,f);
  assert.deepEqual(a,evaluate(reference,f));
  assert.equal(a.ok,true);
  assert.ok(a.friction<=f.mu+1e-9);
 }
});
test('paired-slew guards reject invalid and adverse input',()=>{
 const f=fixtures[0];
 assert.throws(()=>simulate({...reference,release:0},f),/invalid/);
 assert.throws(()=>simulate(reference,{...f,mass:0}),/invalid/);
 for(const patch of candidates){
  const a=evaluate({...reference,...patch},f);
  assert.ok(Number.isFinite(a.loss)&&a.loss>=0);
  assert.ok(a.friction<=f.mu+1e-9);
 }
});
