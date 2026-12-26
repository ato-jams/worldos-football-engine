'use strict';
const assert=require('node:assert/strict');
const test=require('node:test');
const A=require('./adapters/fixed-normal-closure-prefilter.cjs');
const R=require('./adapters/fixed-normal-floor-impulse.cjs');
const dot=(a,b)=>a.reduce((s,v,i)=>s+v*b[i],0),cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]],unit=x=>{const l=Math.hypot(...x);return x.map(v=>v/l)};
test('public independent oracle, separate families, all retained predicates and per-fixture loss',()=>{
 for(const family of [0,1])for(let seed=0;seed<8;seed++){
  const f={seed:251315+16813*seed+family*99532924,family,count:180};
  const results=[0,1,2].map(mode=>A.evaluate({mode},f));
  for(const r of results){assert.equal(r.ok,true,JSON.stringify(r));assert.equal(r.falseReject,0);assert.equal(r.falseAccept,0);assert.equal(r.unsafeBounds,0);assert(r.admitted>0);}
  assert(results[1].loss<results[0].loss);assert(results[2].loss<results[1].loss);
 }
});
test('independent arbitrary admissible Coulomb disk witnesses, no dependence on solver tangent direction',()=>{
 let checked=0;
 for(const family of [0,1])for(const g of A.cases({seed:99833792+family*56987,family,count:251})){
  const x=R.setup(g),b=A.bounds(A.parameters(x)),n=x.n;
  const e=unit(cross(n,Math.abs(n[2])>.8?[1,0,0]:[0,0,1])),u=cross(n,e);
  for(let i=0;i<11;i++)for(let j=0;j<23;j++){
   const t=2*Math.PI*j/23,mag=g.mu*g.jn*i/10;
   const J=n.map((v,k)=>g.jn*v+mag*(Math.cos(t)*e[k]+Math.sin(t)*u[k]));
   const G=x.ground?Math.max(0,-x.c.m*x.ball.v[2]-J[2]):0;
   const q=A.actual(x,{J,G});
   assert(q.vn<=b.vUpper+1e-10,JSON.stringify({q,b}));assert(q.energy>=b.eLower-1e-10,JSON.stringify({q,b}));
   assert(G>=b.minG-1e-11&&G<=b.maxG+1e-11);
   const pre=dot(x.ball.v.map((v,k)=>v-x.bodyV[k]),n);
   const normal=pre+(1/x.c.m+1/x.mass)*x.jn+n[2]*G/x.c.m;
   assert(Math.abs(normal-q.vn)<=1e-10);
   if(q.ok){assert(b.vUpper>=-1e-9-1e-11);assert(b.eLower<=1e-9+1e-11);}
   checked++;
  }
 }
 assert.equal(checked,127006);
});
