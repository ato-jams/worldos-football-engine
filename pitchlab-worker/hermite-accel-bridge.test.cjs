'use strict';
const test=require('node:test'),assert=require('node:assert/strict');
const {evaluate}=require('./adapters/hermite-accel-bridge.cjs');
test('exact quadratic at fixed duration',()=>{
 const f={T:.5,p0:0,p1:.5,v0:0,v1:2,a0:4,a1:4,accBudget:10};
 const r=evaluate({match:1},f);assert.equal(r.ok,true);assert(r.endpoint<1e-10);assert(r.jump<1e-10);assert(Math.abs(r.peak-4)<1e-10);assert(r.jerkEnergy<1e-10);
});
test('same physical endpoint, reflected and translated inputs',()=>{
 const f={T:.25,p0:.1,p1:.12,v0:1,v1:-.1,a0:7,a1:0,accBudget:500};
 const r=evaluate({match:1},f);const a=evaluate({match:1},{...f,p0:2-f.p0,p1:2-f.p1,v0:-f.v0,v1:-f.v1,a0:-f.a0,a1:-f.a1});
 assert(r.ok&&a.ok);for(const k of ['peak','jump','loss','jerkEnergy'])assert(Math.abs(r[k]-a[k])<1e-7);
 assert(evaluate({match:0},f).jump>r.jump);
});
test('acceleration hard budget independent of profile',()=>{
 const f={T:.25,p0:0,p1:1,v0:0,v1:0,a0:7,a1:0,accBudget:1};
 assert(!evaluate({match:0},f).ok);assert(!evaluate({match:1},f).ok);
});
