'use strict';
const test=require('node:test'),assert=require('node:assert/strict');
const A=require('./adapters/support-transition-load-guard.cjs');
const sum=x=>x[0]+x[1],mul=(p,k)=>p.map(x=>x*k),add=(a,b)=>a.map((x,i)=>x+b[i]);
test('candidate parity, independent recipe and known physical load topology',()=>{
 let n=0,independent=0,admit=0;
 for(const family of [0,1])for(let k=0;k<20;k++){
  const spec={seed:76132+k*61731+family*97327511,family,count:120};
  const r=[0,1,2].map(mode=>A.evaluate({mode},spec));
  for(const q of r)assert(q.ok,JSON.stringify(q));assert(r[2].loss<r[1].loss&&r[1].loss<r[0].loss);
  for(const f of A.cases(spec)){
   const q=A.classify(f,2);
   if(!A.scope(f)){assert.equal(q.state,'unknown');continue;}
   n++;
   // Independent scalar direct check: test exactly the retained foot's
   // full normal load requirement and removed foot's prior positive share.
   const ns=f.mask.map(Number),num=sum(ns);
   if(num===0)assert.equal(q.state,'reject');
   if(num!==1)continue;
   const foot=ns.indexOf(1),dropped=1-foot;
   const removedShare=f.old[dropped]/sum(f.old);
   if(removedShare>f.rate*f.dt+1e-9||f.N>f.cap[foot]+1e-7){assert.equal(q.state,'reject');independent++;}
   if(q.state==='admit'){assert(removedShare<=f.rate*f.dt+1e-9);assert(f.N<=f.cap[foot]+1e-7);admit++;}
  }
 }
 assert(n>4500&&independent>2700&&admit>150);
});
test('constructed pressure/load witnesses at the release threshold; no share overwrite',()=>{
 const z={knownFlat:true,fixedForce:true,zeroHorizontalMoment:true,constantWithinTick:true,N:700,mass:73,g:9.81,h:.8,dt:1/480,rate:3,mu:.8,p:[0,0],v:[0,0],drag:[0,0],vz:0,dragZ:0,F:[0,0],old:[350,350],cap:[850,850],mask:[true,false],patch:[[[-.1,-.05],[.1,-.05],[.1,.05],[-.1,.05]],[[-.1,.11],[.1,.11],[.1,.21],[-.1,.21]]]};
 for(const i of [0,1])for(const d of [-2e-8,0,2e-8,.4]){
  const f=structuredClone(z),removed=1-i,w=f.rate*f.dt+d;
  f.mask=[i===0,i===1];f.old[i]=700*(1-w);f.old[removed]=700*w;f.p=[0,.16*i];
  const out=A.classify(f,2);if(d>0)assert.equal(out.state,'reject');else assert(['admit','unknown'].includes(out.state));
 }
 // For dual support construct an actual uniform nonnegative pressure
 // distribution with exactly fixed total and chosen share, then COM and
 // capture are strictly inside stationary polygon; numerical support guard.
 for(let j=0;j<=1000;j++){const f=structuredClone(z),w=.1+j*.0008;
  f.mask=[true,true];f.old=[700*w,700*(1-w)];f.p=[0,.16*(1-w)];
  const out=A.classify(f,2);assert.equal(out.state,'admit');
 }
});
test('rotation/translation and side exchange (nonboundary only); malformed decline',()=>{
 let checked=0;
 for(const f of A.cases({seed:793217,family:1,count:500})){
  const q=A.classify(f,2);if(q.state==='unknown')continue;
  const phi=.87,co=Math.cos(phi),si=Math.sin(phi),R=p=>[p[0]*co-p[1]*si,p[0]*si+p[1]*co],P=p=>add(R(p),[1.67,-.91]);
  const y={...f,patch:f.patch.map(p=>p.map(P)).reverse(),p:P(f.p),v:R(f.v),F:R(f.F),drag:R(f.drag),mask:f.mask.slice().reverse(),old:f.old.slice().reverse(),cap:f.cap.slice().reverse()};
  assert.equal(A.classify(y,2).state,q.state);checked++;
 }
 assert(checked>450);for(const f of [{},null,{knownFlat:true}])assert.equal(A.classify(f,2).state,'unknown');
});
