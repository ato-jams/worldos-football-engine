'use strict';
const {test}=require('node:test');
const assert=require('node:assert/strict');
const {evaluate,controls,value,certify}=require('./adapters/swing-cert.cjs');
const t=require('./queue.json').tasks.find(x=>x.id==='synthetic-swing-continuous-certificate');
const sample={
 p0:[.2,-.11,.09],p1:[.3,.17,.12],v0:[.1,-.25,.15],v1:[-.3,.13,-.04],
 a0:[1,-2,3],a1:[-.5,4,-3],hip0:[0,0,.82],hipV:[.1,-.15,0],
 floor:.015,speed:3,acc:35,jerk:400,reach:1.03,T:[.24,.45,.7,.96]
};
const near=(a,b)=>a.forEach((v,k)=>assert.ok(Math.abs(v-b[k])<1e-10));
test('quintic controls reconstruct all endpoints including acceleration and moving hip',()=>{
 for(const T of sample.T){
  const [p,v,a,,r]=controls(sample,T);
  near(value(p,0),sample.p0); near(value(p,1),sample.p1);
  near(value(v,0),sample.v0); near(value(v,1),sample.v1);
  near(value(a,0),sample.a0); near(value(a,1),sample.a1);
  near(value(r,1),sample.p1.map((x,k)=>x-sample.hip0[k]-sample.hipV[k]*T));
 }
});
test('synthetic fixtures: all profiles match fixed-depth guard and deterministic result',()=>{
 // The fixture queue may advance; the dedicated adapter's independent tests continue to work.
 const cases=t?[...t.training,...t.holdout]:[sample];
 for(const f of cases)for(let firstDepth=0;firstDepth<=6;firstDepth++){
  const r=evaluate({firstDepth},f);
  assert.ok(r.ok);
  assert.deepEqual(r,evaluate({firstDepth},f));
 }
});
test('certification covers interior extrema, actual witness and explicit unknown',()=>{
 const f={...sample,p0:[0,.1,.1],p1:[.32,.1,.1],v0:[0,0,0],v1:[0,0,0],a0:[0,0,0],a1:[0,0,0],speed:.58,T:[1]};
 assert.equal(certify(f,1,0).verdict,'witness');
 assert.equal(certify({...f,speed:.8},1,0).verdict,'certified');
 assert.equal(certify({...f,speed:.8,p0:[0,.1,f.floor]},1,0).verdict,'unknown');
 assert.equal(certify({...f,speed:.8,p1:[.32,.1,0]},1,0).verdict,'witness');
});
test('reflection, rotation and translation preserve classifications',()=>{
 const transforms=[
   ([x,y,z])=>[-x,y,z],
   ([x,y,z])=>[x*Math.cos(.77)-y*Math.sin(.77),x*Math.sin(.77)+y*Math.cos(.77),z],
   ([x,y,z])=>[x,y,z]
 ];
 for(const [i,transform] of transforms.entries()){
  const f={...sample};
  for(const k of ['p0','v0','a0','p1','v1','a1','hip0','hipV'])f[k]=transform(sample[k]);
  if(i===2)for(const k of ['p0','p1','hip0'])f[k]=f[k].map((x,j)=>x+[3,-2,.5][j]);
  if(i===2) f.floor+=.5;
  assert.deepEqual(evaluate({firstDepth:0},f).rows.map(r=>r.verdict),evaluate({firstDepth:0},sample).rows.map(r=>r.verdict));
 }
});
test('invalid input and evaluation budget are explicit',()=>{
 for(const f of [{...sample,T:[.04]},{...sample,v0:[Infinity,0,0]},{...sample,p0:[1e200,0,0]},{...sample,acc:0},{...sample,T:[.9,.8]}])
  assert.equal(evaluate({firstDepth:0},f).ok,false);
 assert.equal(evaluate({firstDepth:7},sample).ok,false);
 const r=evaluate({firstDepth:0},sample);
 assert.ok(r.rows.every(x=>x.boundNodes<=127&&x.splitNodes<=63));
});
test('dense independent point evaluation on certified intervals never exceeds proxy guards',()=>{
 let seed=517;
 const random=()=>((seed=(Math.imul(seed,1664525)+1013904223)>>>0)/2**32);
 const cases=Array.from({length:50},()=>({
   ...sample,p1:[.5*(random()-.1),.5*(random()-.5),.03+.13*random()],
   v0:[random()-.5,random()-.5,random()-.5],v1:[random()-.5,random()-.5,random()-.5]
 }));
 for(const f of cases){
  const result=evaluate({firstDepth:0},f);
  assert.ok(result.ok);
  for(const r of result.rows.filter(r=>r.verdict==='certified')){
   const cs=controls(f,r.T);
   for(let k=0;k<=128;k++){
    const p=cs.map(c=>value(c,k/128));
    assert.ok(p[0][2]>=f.floor);
    for(let j=1;j<5;j++)assert.ok(Math.hypot(...p[j])<=[f.speed,f.acc,f.jerk,f.reach][j-1]);
   }
  }
 }
});

test('small short-duration jerk is not a false violation under large translation',()=>{
 const T=.05,J=9.95e-7,origin=90;
 const f={...sample,p0:[origin,0,.1],p1:[origin+J*T**3/6,0,.1],
  v0:[0,0,0],a0:[0,0,0],v1:[J*T*T/2,0,0],a1:[J*T,0,0],
  hip0:[origin,0,.82],hipV:[0,0,0],jerk:1e-6,T:[T]};
 // Exactly preserve the double-represented displacement, not a fresh rounded target.
 const local={...f,p0:[0,0,.1],p1:[f.p1[0]-origin,0,.1],hip0:[0,0,.82]};
 const globalResult=certify(f,T,0),localResult=certify(local,T,0);
 assert.equal(globalResult.verdict,'certified');
 assert.equal(localResult.verdict,'certified');
 assert.deepEqual(controls(f,T)[3],controls(local,T)[3]);
 assert.throws(()=>certify(f,T,7),RangeError);
 assert.throws(()=>certify(f,.01,0),RangeError);
});
