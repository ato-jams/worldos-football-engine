'use strict';
const {test}=require('node:test'),assert=require('node:assert/strict');
const a=require('./adapters/leg-centerline-bound.cjs'),f=require('./fixtures/leg-centerline-bound.cjs');
test('sampled geometry: identical guard masks, separate triangle oracle, holdout',()=>{
 for(const x of [...f.training,...f.holdout]){
  const A=a.evaluate({mode:0},x),B=a.evaluate({mode:1},x);assert(A.ok);assert(B.ok,JSON.stringify(B));assert(B.loss<1);assert.equal(A.rejected,B.rejected);assert.equal(A.clear,B.clear);assert.equal(A.unknown,B.unknown);
 }
});
test('known 3D geometry and degeneracy',()=>{
 const near=(a,b)=>assert(Math.abs(a-b)<1e-9);
 near(a.distance([[0,0,0],[1,0,0]],[[.5,-1,.1],[.5,1,.1]]),.1);
 near(a.distance([[0,0,0],[0,0,0]],[[1,-1,0],[1,1,0]]),1);
 near(a.distance([[0,0,0],[1,0,0]],[[0,.2,0],[1,.2,0]]),.2);
 near(a.distance([[0,0,0],[1,0,0]],[[2,0,0],[3,0,0]]),1);
 assert.equal(a.classify([[0,0,0],[1,0,0]],[[0,.2,0],[1,.2,0]],.2,1).state,'unknown');
 assert.equal(a.classify([],[],.2,1).state,'unknown');
});
test('continuous synchronous crossing despite both clear endpoints',()=>{
 const A=[[0,0,-1],[0,0,1]],B0=[[-1,-1,0],[-1,1,0]],B1=[[1,-1,0],[1,1,0]];
 assert.equal(a.classify(A,B0,.1).state,'clear');assert.equal(a.classify(A,B1,.1).state,'clear');
 assert.equal(a.interval(A,A,B0,B1,.1,0,0).state,'violation');
 assert.equal(a.interval(A,A,B0,B1,.1,.2,.2,3).state,'unknown');
 assert.equal(a.interval(A,A,B0,B0,.1,.2,.2).state,'clear');
 assert.equal(a.interval(A,A,B0,B0,.1,undefined,0).state,'unknown');
});
test('continuous certificate falsification: dense independent triangle checks',()=>{
 for(let i=0;i<200;i++){
  const x=(i%20-10)*.08,y=(Math.floor(i/20)-5)*.09;
  const A=[[0,0,0],[0,0,1]],A1=[[y,.1,0],[x,.1,1]],B=[[x,-.4,.2],[x,.5,.8]],B1=[[x+.2,y,.2],[x-.2,y+.6,.8]],e=.015,m=.09;
  let sample=Infinity;
  for(let k=0;k<=200;k++){
   const t=k/200,M=(a,b)=>a.map((p,j)=>p.map((v,d)=>v+(b[j][d]-v)*t));
   sample=Math.min(sample,a.oracle(M(A,A1),M(B,B1)));
  }
  const q=a.interval(A,A1,B,B1,m,e,e);
  if(q.state==='clear')assert(sample+1e-8>=m+2*e);
  if(q.state==='violation')assert(sample<=m-2*e+.01); // discrete sample may miss exact min, Lipschitz slack
 }
});
