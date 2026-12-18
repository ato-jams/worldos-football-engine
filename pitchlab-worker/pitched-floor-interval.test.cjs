'use strict';
const {test}=require('node:test'),assert=require('node:assert/strict');
const {exact,evaluate}=require('./adapters/pitched-floor-interval.cjs');
test('safe endpoints can hide a floor crossing',()=>{
 const f={z0:0,z1:.12*Math.sin(.5),a0:0,a1:.5,endpoints:[-.12,.08],margin:0};
 assert.ok(exact(f)<0);for(const mode of [0,1,2])assert.equal(evaluate({mode,segments:16},f).accepted,false);
});
test('bounds conservative on independent generated angles and translations',()=>{
 for(let i=0;i<1000;i++){
  const f={z0:.025+.02*Math.sin(i),z1:.035+.03*Math.cos(i*.47),a0:.7*Math.sin(i*.13),a1:.9*Math.cos(i*.27),endpoints:[-.12,.08],margin:0};
  for(const mode of [0,1,2])assert.ok(evaluate({mode,segments:8},f).ok);
 }
});
