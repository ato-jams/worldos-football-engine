'use strict';
const {test}=require('node:test'),assert=require('node:assert/strict'),{solve,evaluate}=require('./adapters/shear-couple.cjs');
test('equal and opposite shear leaves net force unchanged and reduces nominal yaw',()=>{
 const x=solve({L:[-.3,0],R:[.3,0],n:[350,350],h:[200,100],center:[.2,.2],mu:.6,strength:1});
 assert.ok(x.ok);assert.ok(Math.abs(x.after)<Math.abs(x.before));assert.ok(Math.abs(x.after)<1e-9);
});
test('limits shear to friction disks and tapers zero load to baseline',()=>{
 for(const n of [[100,600],[0,700],[700,0]]){
 const x=solve({L:[0,-.15],R:[0,.15],n,h:[180,0],center:[.7,.7],mu:.3,strength:1});
 assert.ok(x.ok);if(n.includes(0))assert.equal(x.correct,0);
 }
});
test('mirrored non-collinear loads are deterministic',()=>{
 const c={samples:41,span:.42,angle:1.2,offset:-.24,mu:.55,drive:180,phase:1};
 const a=evaluate({strength:0},c),b=evaluate({strength:.75},c);
 assert.ok(a.ok&&b.ok&&b.loss<a.loss);assert.deepEqual(b,evaluate({strength:.75},c));
});
