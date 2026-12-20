'use strict';
const T=require('node:test'),assert=require('node:assert/strict');
const A=require('./adapters/hard-wrench-hierarchy.cjs'),S=require('./adapters/variable-load-cop-interval.cjs');
const eps=1e-7,norm=a=>Math.hypot(...a),sub=(a,b)=>a.map((x,i)=>x-b[i]),add=(a,b)=>a.map((x,i)=>x+b[i]),mul=(a,k)=>a.map(x=>x*k),dot=(a,b)=>a[0]*b[0]+a[1]*b[1];
function random(seed){return ()=>{seed=(Math.imul(1664525,seed)+1013904223)>>>0;return seed/4294967296;};}
function lineFixture(seed,index){
 const r=random(seed),N=100+500*r(),h=.35+1.1*r(),a=-.27+.4*r(),b=-.1+.4*r(),wa=.06*r(),wb=.06*r();
 const f={N,h,mu:.05+.6*r(),actuator:N*(.05+.6*r()),caps:[N*(.25+1.1*r()),N*(.25+1.1*r())],rate:.8+2*r(),dt:.005+.2*r(),previousPositiveNormal:index%7!==0,previousShare:r(),patches:[[[a-wa,0],[a+wa,0]],[[b-wb,0],[b+wb,0]]],com:[0,0],scheduled:[r()*.5,.5+r()*.5],planes:[{n:[1,0],anchor:[-.12+.35*r(),0]},{n:[-1,0],anchor:[-.25+.35*r(),0]}],requested:[N*(r()-.5),N*.12*(r()-.5)],sameMomentReference:true,fixedCoplanar:true,zeroHorizontalMoment:true,commonMu:true,independentPressureShear:true,knownLoadCaps:true,knownSlewHistory:true};
 if(index%13===0)f.patches[0]=[[a,0]];if(index%17===0)f.patches[1]=[[b,0]];if(index%19===0)f.patches[0]=[];if(index%23===0)f.caps[1]=0;
 return f;
}
// Independent one-dimensional closed-form oracle. Compute load share
// interval, both weighted interval endpoints, then scalar intersection of
// line, friction/actuator disk and optional halfplanes. No hull/project/
// pressure-witness implementation from the candidate is called here.
function lineOracle(f,N,scheduled=false,capture=false,broad=false){
 let lo=0,hi=1;if(f.previousPositiveNormal){lo=Math.max(lo,f.previousShare-f.rate*f.dt);hi=Math.min(hi,f.previousShare+f.rate*f.dt);}
 if(!f.patches[0].length||f.caps[0]===0)hi=0;if(!f.patches[1].length||f.caps[1]===0)lo=1;
 if(!broad){lo=Math.max(lo,1-f.caps[1]/N);hi=Math.min(hi,f.caps[0]/N);}
 if(scheduled){lo=Math.max(lo,f.scheduled[0]);hi=Math.min(hi,f.scheduled[1]);}if(lo>hi)return {kind:'empty'};
 const xmin=f.patches.map(x=>x.length?Math.min(...x.map(p=>p[0])):0),xmax=f.patches.map(x=>x.length?Math.max(...x.map(p=>p[0])):0),weights=[lo,hi];
 const R=broad?(f.actuator===0?0:f.h*f.mu):f.h*Math.min(f.mu,f.actuator/N);
 let l=Math.max(-R,Math.min(...weights.map(w=>w*xmin[0]+(1-w)*xmin[1]))),u=Math.min(R,Math.max(...weights.map(w=>w*xmax[0]+(1-w)*xmax[1])));
 if(capture)for(const p of f.planes){if(p.n[0]>0)u=Math.min(u,p.anchor[0]);else l=Math.max(l,p.anchor[0]);}
 if(l>u)return {kind:'empty'};
 const target=-f.h*f.requested[0]/N,x=Math.max(l,Math.min(u,target));return {kind:'positive',x,range:[lo,hi],distance:Math.abs(x)};
}
T('hard-positive fallback classifications separate deadline, capture, joint and model incapability',()=>{
 const rec={seed:10,index:0,family:0};for(const [view,hard,joint,reason,lower] of [[1,'positive','empty','deadline',null],[2,'positive','empty','capture',null],[3,'positive','empty','coupled-control-conflict',null],[4,'empty','empty','disk-disjoint','all-positive-empty'],[5,'empty','empty','disk-disjoint','lower-positive-witness'],[7,'empty','empty','load-interval-empty','all-positive-empty'],[11,'empty','empty','load-interval-empty','lower-positive-witness'],[13,'empty','empty','load-interval-empty','all-positive-empty'],[18,'positive','empty','deadline-and-capture',null]]){
  const f=A.fixture(rec,view),q=A.run(f,4);assert.equal(q.hard,hard);assert.equal(q.joint,joint);assert.equal(q.reason,reason);assert.equal(q.lowerNormal?.kind??null,lower);if(hard==='positive'){assert.ok(q.wrench?.ok);assert.equal(q.wrench.normal,f.N);}else assert.equal(q.wrench,null);
  if(lower==='lower-positive-witness'){assert.ok(q.lowerNormal.actual.ok);assert.ok(q.lowerNormal.normal>0&&q.lowerNormal.normal<f.N);}
 }
});
T('N=0 has exactly zero force and no normalized share/CoP; no stale normal history or fake goal',()=>{
 const f=A.fixture({seed:2,index:0,family:0},6);f.previousPositiveNormal=true;f.previousShare=.75;f.requested=[900,500];const q=A.run(f,4);
 assert.equal(q.kind,'zero');assert.equal(q.joint,'not-evaluated');assert.deepEqual(q.wrench,{normal:0,force:[0,0],share:null,cop:null});assert.equal(q.history,'undefined-at-zero');assert.equal(A.run({...f,mu:null},4).kind,'unknown');
});
T('contact degeneracy: point/segment and one-patch contact with known missing history',()=>{
 const rec={seed:77,index:1,family:1};for(const view of [8,9,10,14,20]){
  const f=A.fixture(rec,view),q=A.run(f,4);assert.equal(q.hard,'positive',view);assert.ok(q.wrench.ok,view);if(view===8||view===20)assert.equal(q.history,'no-normalized-share-history');
  assert.ok(q.wrench.error.cop<eps);assert.ok(q.wrench.error.moment<eps*Math.max(1,f.N));
 }
});
T('roundoff-near-inverted load interval is unknown, not an empty proof',()=>{
 const f=lineFixture(7,2);f.previousPositiveNormal=true;f.previousShare=.5;f.rate=0;f.patches=[[[-.1,0]],[[.1,0]]];f.caps=[(.5-1e-10)*f.N,f.N];
 const q=A.run(f,4);assert.equal(q.hard,'unknown');assert.equal(q.lowerNormal,null);
 f.caps[0]=(.5-1e-5)*f.N;const r=A.run(f,4);assert.equal(r.hard,'empty');assert.equal(r.lowerNormal.kind,'lower-positive-witness');
});
T('1-D independent closed-form oracle parity on 900 generated positive-normal cases, including no/point/segment contact',()=>{
 let positives=0,empties=0,lower=0;for(let i=0;i<900;i++){
  const f=lineFixture(945103+i*6173,i),hard=lineOracle(f,f.N),joint=lineOracle(f,f.N,true,true),deadline=lineOracle(f,f.N,true,false),capture=lineOracle(f,f.N,false,true),expected=joint.kind==='positive'?joint:hard;
  const a=A.run(f,0),b=A.run(f,4);for(const q of [a,b]){assert.equal(q.hard,hard.kind,`hard ${i}`);assert.equal(q.joint,joint.kind,`joint ${i}`);assert.equal(q.deadline,deadline.kind);assert.equal(q.capture,capture.kind);if(hard.kind==='positive'){assert.ok(q.wrench.ok);assert.ok(norm(sub(q.wrench.cop,[expected.x,0]))<eps);assert.ok(norm(sub(q.wrench.force,[-f.N*expected.x/f.h,0]))<eps*f.N);if(joint.kind==='positive')assert.ok(q.wrench.share>=joint.range[0]-eps&&q.wrench.share<=joint.range[1]+eps);}
   else{const broad=lineOracle(f,f.N,false,false,true);assert.equal(q.wrench,null);if(broad.kind==='empty')assert.equal(q.lowerNormal.kind,'all-positive-empty');else if(q.lowerNormal.kind==='lower-positive-witness'){const n=q.lowerNormal.normal,newOracle=lineOracle(f,n);assert.ok(n>0&&n<f.N);assert.equal(newOracle.kind,'positive');assert.ok(q.lowerNormal.actual.ok);lower++;}}
  }
  positives+=Number(hard.kind==='positive');empties+=Number(hard.kind==='empty');
 }
 assert.ok(positives>100&&empties>100&&lower>100,{positives,empties,lower});
});
T('full-dimensional selected CoP/load witness checked by prior independent lifted-pressure oracle',()=>{
 let checked=0;for(let index=0;index<24;index++)for(const view of [0,1,2,16,17,21,22,23]){
  const f=A.fixture({seed:74123+index*3451,index,family:index%2},view),q=A.run(f,4);if(q.kind!=='positive')continue;
  const lower=q.joint==='positive'?f.scheduled[0]:0,upper=q.joint==='positive'?f.scheduled[1]:1,actual=q.wrench;
  const x=S.exact({patches:f.patches,cop:add(f.com,actual.cop),total:f.N,previous:f.previousPositiveNormal?f.previousShare:.5,slew:f.previousPositiveNormal?f.rate:10,dt:f.previousPositiveNormal?f.dt:1,lower,upper,target:.5,cap:f.caps,fixedPatches:true,coplanar:true,knownCop:true,knownTotalNormal:true,knownPreviousLoad:true,knownSlew:true,knownCaps:true,sameReference:true});
  if(x.kind==='unknown')continue;assert.equal(x.kind,'feasible');assert.ok(actual.share>=x.range[0]-eps&&actual.share<=x.range[1]+eps);checked++;
 }
 // Boundary projections are deliberately unresolved by the earlier
 // full-dimensional solver; only decided reference classifications count.
 assert.ok(checked>=40,checked);
 let interior=0;for(let index=0;index<160;index++){
  const f=A.fixture({seed:113993+index*3451,index,family:index%2},0),centers=f.patches.map(p=>mul(p.reduce(add,[0,0]),1/p.length)),a=f.previousShare,p=add(mul(centers[0],a),mul(centers[1],1-a));
  f.mu=1.4;f.actuator=2*f.N;f.caps=[f.N,f.N];f.planes=[];f.scheduled=[0,1];f.requested=mul(sub(p,f.com),-f.N/f.h);
  const q=A.run(f,4);assert.equal(q.kind,'positive');assert.equal(q.joint,'positive');assert.ok(norm(sub(q.wrench.cop,sub(p,f.com)))<eps);
  const x=S.exact({patches:f.patches,cop:p,total:f.N,previous:f.previousShare,slew:f.rate,dt:f.dt,lower:0,upper:1,target:a,cap:f.caps,fixedPatches:true,coplanar:true,knownCop:true,knownTotalNormal:true,knownPreviousLoad:true,knownSlew:true,knownCaps:true,sameReference:true});
  assert.equal(x.kind,'feasible');assert.ok(q.wrench.share>=x.range[0]-eps&&q.wrench.share<=x.range[1]+eps);interior++;
 }
 assert.equal(interior,160);
});
T('proper physical vector transform and left/right role-swap preserves status and nearest force',()=>{
 const R=([x,y])=>[-.6*x+.8*y,.8*x+.6*y],P=p=>add(R(p),[3,-4]);
 for(let view=0;view<24;view++){
  const f=A.fixture({seed:919143,index:2,family:1},view),g={...f,patches:f.patches.slice().reverse().map(a=>a.map(P)),caps:f.caps.slice().reverse(),previousShare:f.previousPositiveNormal&&Number.isFinite(f.previousShare)?1-f.previousShare:f.previousShare,scheduled:[1-f.scheduled[1],1-f.scheduled[0]],com:P(f.com),requested:R(f.requested),planes:f.planes.map(p=>({n:R(p.n),anchor:P(p.anchor)}))};
  const a=A.run(f,4),b=A.run(g,4);assert.deepEqual([a.hard,a.joint,a.deadline,a.capture,a.reason],[b.hard,b.joint,b.deadline,b.capture,b.reason],view);if(a.wrench&&b.wrench){assert.ok(norm(sub(R(a.wrench.force),b.wrench.force))<eps*Math.max(1,f.N));if(a.wrench.normal>0){assert.ok(b.wrench.ok);assert.ok(norm(sub(R(a.wrench.cop),b.wrench.cop))<eps);}}
 }
});
for(const family of [0,1])for(let index=0;index<10;index++)T(`same complete finite-model oracle outputs, family ${family}, fixture ${index}`,()=>{
 const f={seed:268931+index*8419+family*111931,index,family};for(let mode=0;mode<=4;mode++){
  const x=A.evaluate({mode},f);assert.equal(x.ok,true,JSON.stringify(x.rows.filter(p=>p.mismatch)));assert.equal(x.views,24);assert.equal(x.falsePass,0);assert.equal(x.falseReject,0);assert.equal(x.mismatches,0);assert.ok(x.loss<=1+1e-12);assert.ok(x.maxShareError<eps&&x.maxPressureError<eps);
 }
});
