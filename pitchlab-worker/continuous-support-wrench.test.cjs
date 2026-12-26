'use strict';
const test=require('node:test'),assert=require('node:assert/strict'),A=require('./adapters/continuous-support-wrench.cjs');
const near=(a,b,t=1e-8)=>assert(Math.abs(a-b)<=t,`${a} != ${b}`);
const base=()=>({m:70,z:.8,T:.01,x:.1,v:0,F0:0,p0:.1,Frequest:0,L0:.05,L1:.05,left:0,right:.2,mu:.5,maxForceRate:3000,maxPointNormalRate:1000,planar:true,fixedSupport:true,constantHeight:true,constantNormal:true});
function solve(f){const p=A.propose(f,1).proposal,o=A.oracle(f);assert(o.ok);assert(A.admission(f,p).ok);near(p.F,o.F);near(p.p,o.p);return p;}
test('static equilibrium and analytically integrated affine flow',()=>{
 let f=base(),p=solve(f);near(p.F,0);near(p.p,.1);near(p.x,.1);near(p.v,0);near(p.L,.05);
 f={...f,Frequest:.7};const u=A.ranges(f),p1=.1002,F1=.7,z=A.independently(f,F1,p1);f.L1=z.L;
 p=solve(f);near(p.F,F1);near(p.p,p1);near(p.x,f.x+F1*f.T*f.T/(6*f.m));near(p.v,F1*f.T/(2*f.m));near(p.J,F1*f.T/2);
 near(z.L,f.L0+f.T*(u.N*(F1*f.T*f.T/(24*f.m)-.0001)-f.z*F1/2));
});
test('force-first step rejected when angular-closure pressure needs coupled rate bound; same guard',()=>{
 const f={...base(),Frequest:10,maxPointNormalRate:100};
 assert(!A.admission(f,A.propose(f,0).proposal).ok);
 const p=solve(f),r=A.ranges(f);near(p.p,r.pl);assert(p.F>0&&p.F<10);
});
test('joint projection equals independent clipped torque line in training and holdout; unknowns withheld',()=>{
 let improved=0,unknown=0,known=0;for(let family=0;family<2;family++)for(const f of A.fixtures({family,seed:527182+family*311,count:500})){
   const before=JSON.stringify(f),o=A.oracle(f),p=A.propose(f,1).proposal,a=A.admission(f,p),b=A.admission(f,A.propose(f,0).proposal);
   assert.equal(JSON.stringify(f),before);assert.equal(o.ok,a.ok,JSON.stringify(f));if(!o.ok){unknown++;assert(!b.ok);continue}
   known++;if(!b.ok)improved++;near(p.F,o.F);near(p.p,o.p);assert(a.angular<1e-9&&a.linear<1e-9&&a.pointResidual<1e-9&&a.rateExcess<1e-5);
 }assert(improved>200&&known>300&&unknown>50);
});
test('translation, mirror, exact rerun, zero slew edges',()=>{
 for(const f of A.fixtures({family:1,seed:736718,count:200}).filter(f=>A.oracle(f).ok)){
   const p=solve(f),s=2.7,q=solve({...f,x:f.x+s,p0:f.p0+s,left:f.left+s,right:f.right+s});
   near(q.F,p.F);near(q.p,p.p+s);near(q.x,p.x+s);near(q.v,p.v);near(q.L,p.L);
   const r=solve({...f,x:-f.x,v:-f.v,F0:-f.F0,Frequest:-f.Frequest,p0:-f.p0,left:-f.right,right:-f.left,L0:-f.L0,L1:-f.L1});
   near(r.F,-p.F);near(r.p,-p.p);near(r.x,-p.x);near(r.v,-p.v);near(r.L,-p.L);assert.deepEqual(p,A.propose(f,1).proposal);
 }
 const f={...base(),maxForceRate:0,maxPointNormalRate:0};assert(A.oracle(f).ok);assert(A.admission(f,solve(f)).ok);
 const bad={...f,L1:.2};assert(!A.oracle(bad).ok&&!A.propose(bad,1).proposal);
});
test('scope, ledger, continuity, rate and nonfinite tamper rejection',()=>{
 const f=base(),p=solve(f);
 for(const m of [x=>x.m=0,x=>x.T=0,x=>x.mu=-1,x=>x.z=0,x=>x.left=x.right,x=>x.fixedSupport=false,x=>x.constantHeight=false,x=>x.constantNormal=false,x=>x.planar=false,x=>x.p0=-.01,x=>x.F0=1e4,x=>x.L0=NaN]){
   const q=structuredClone(f);m(q);assert(!A.scope(q));assert(!A.admission(q,p).ok);
 }
 for(const m of [x=>x.F=1e5,x=>x.p=.21,x=>x.F=.3,x=>x.p=.10005,x=>x.L+=.001,x=>x.x+=.001,x=>x.v+=.001,x=>x.J+=.001,x=>x.startF=1,x=>x.startP+=.001,x=>x.F=NaN,x=>x.p=-Infinity]){
   const q=structuredClone(p);m(q);assert(!A.admission(f,q).ok,JSON.stringify(q));
 }
});
