'use strict';
const test=require('node:test'),assert=require('node:assert/strict');
const {evaluate}=require('./adapters/airborne-sole-pivot.cjs');
const f={n:85,travel:.38,lift:.025,amplitude:.26,back:.09,front:.17,ankle:.075};
test('a fixed in-flight pivot needs clearance',()=>{
 const base=evaluate({mode:0},f),bare=evaluate({mode:1},f),bounded=evaluate({mode:2},f);
 assert.ok(base.ok);assert.ok(!bare.ok&&bare.floor<0);assert.ok(bounded.ok);assert.ok(bounded.loss<base.loss*.5);
});
test('rigidity and endpoints survive in-flight rotation',()=>{
 for(const mode of [0,1,2,3]){
  const q=evaluate({mode},f);assert.ok(q.rigid<1e-10&&q.fixed);
 }
});
